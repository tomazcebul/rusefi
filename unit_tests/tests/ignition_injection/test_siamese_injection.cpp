/*
 * @file test_siamese_injection.cpp
 *
 * Injection start angles in sequential mode, the reference for the sequential siamese mode.
 */

#include "pch.h"
#include "fuel_math.h"
#include "injector_model.h"

using ::testing::StrictMock;

namespace {

// 25 us per crank degree: 1 ms of injector pulse spans 40 crank degrees.
constexpr float OneDegreeUs = 25;

// Four cylinders, firing order 1-3-4-2, End-of-injection timing, timing not frozen.
// A non-zero nominal pulse: with none, the start angles are kept as in a fuel cut.
void setupFourCylinderEndTiming(injection_mode_e mode) {
	engineConfiguration->cylindersCount = 4;
	engineConfiguration->firingOrder = FO_1_3_4_2;
	engineConfiguration->injectionMode = mode;
	engineConfiguration->injectionTimingMode = InjectionTimingMode::End;
	engine->rpmCalculator.oneDegreeUs = OneDegreeUs;
	engine->engineState.shouldUpdateInjectionTiming = true;
	engine->engineState.injectionDuration = 4;
}

float startAngle(size_t eventIndex) {
	return engine->injectionEvents.elements[eventIndex].injectionStartAngle;
}

} // namespace

// End timing advances the start angle by the nominal pulse of the untrimmed fuel mass,
// the same for every cylinder; a cylinder's own trimmed mass does not enter the angle.
TEST(SiameseInjection, SequentialStartUsesNominalPulse) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL);

	// The injector model must not be asked for a per-cylinder pulse.
	StrictMock<MockInjectorModel2> im;
	engine->module<InjectorModelPrimary>().set(&im);

	// Nominal pulse 4 ms = 160 degrees; pulse end 531 degrees after compression TDC.
	engine->engineState.injectionDuration = 4;
	engine->engineState.injectionOffset = 531;
	// Cylinder 1 carries a 20 % trim; the start angles ignore it.
	setArrayValues(engine->engineState.injectionMass, 0.020f);
	engine->engineState.injectionMass[0] = 0.024f;

	engine->injectionEvents.addFuelEvents();

	// Start = 531 - 160 = 371 degrees after each cylinder's TDC; event i fires 180 * i
	// degrees after cylinder 1 (order 1, 3, 4, 2), wrapped to the 720 degree cycle.
	EXPECT_NEAR(371, startAngle(0), 1e-3);
	EXPECT_NEAR(551, startAngle(1), 1e-3);
	EXPECT_NEAR(11, startAngle(2), 1e-3);
	EXPECT_NEAR(191, startAngle(3), 1e-3);
}

namespace {

using ::testing::_;
using ::testing::FloatEq;
using ::testing::NiceMock;
using ::testing::Return;

// Mini layout: cylinders 1 and 4 (numbers 0 and 3) open their inlet second in their port and use table 2.
void selectMiniTables() {
	setArrayValues(engineConfiguration->injectionPhaseSelect, 0);
	engineConfiguration->injectionPhaseSelect[0] = 1;
	engineConfiguration->injectionPhaseSelect[3] = 1;
}

// Table 1 ends the pulse 531 degrees after compression TDC, table 2 at 581 (the ends of the
// windows in which only the own inlet valve is open, inlet 9 deg BTDC / 41 deg ABDC).
void setSiameseActive() {
	engine->engineState.injectionOffset = 531;
	engine->engineState.injectionOffset2 = 581;
	engine->engineState.injectionStage2Fraction = 0;
	engine->engineState.siameseInjectionState = SiameseInjectionState::Active;
}

void setMiniWindows() {
	engineConfiguration->injectionWindowCheck = true;
	engineConfiguration->injectionWindowStart[0] = 351;
	engineConfiguration->injectionWindowLength[0] = 180;
	engineConfiguration->injectionWindowStart[1] = 401;
	engineConfiguration->injectionWindowLength[1] = 180;
}

// Fires every injection event of one cycle at its own start angle.
void injectOneCycle() {
	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		auto& event = engine->injectionEvents.elements[i];
		float start = event.injectionStartAngle;
		event.onTriggerTooth(getTimeNowNt(), start, start + 1);
	}
}

} // namespace

// SSI-TST-002: each cylinder takes its phase from its selected table.
TEST(SiameseInjection, StartAngleFromSelectedTable) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL_SIAMESE);
	selectMiniTables();
	setSiameseActive();
	setArrayValues(engine->engineState.injectionMass, 0.020f);

	NiceMock<MockInjectorModel2> im;
	ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(4.0f));
	engine->module<InjectorModelPrimary>().set(&im);

	engine->injectionEvents.addFuelEvents();

	// 4 ms = 160 degrees. Cylinder 1: 581 - 160 = 421; cylinder 3: 531 - 160 + 180 = 551;
	// cylinder 4: 421 + 360 = 781 = 61; cylinder 2: 371 + 540 = 911 = 191.
	EXPECT_NEAR(421, startAngle(0), 1e-3);
	EXPECT_NEAR(551, startAngle(1), 1e-3);
	EXPECT_NEAR(61, startAngle(2), 1e-3);
	EXPECT_NEAR(191, startAngle(3), 1e-3);
}

// SSI-TST-003: End timing uses the cylinder's own trimmed pulse.
TEST(SiameseInjection, StartUsesTrimmedPulse) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL_SIAMESE);
	setArrayValues(engineConfiguration->injectionPhaseSelect, 0);
	setSiameseActive();
	setArrayValues(engine->engineState.injectionMass, 0.020f);
	engine->engineState.injectionMass[0] = 0.024f;

	StrictMock<MockInjectorModel2> im;
	EXPECT_CALL(im, getInjectionDuration(FloatEq(0.020f))).WillRepeatedly(Return(4.0f));
	EXPECT_CALL(im, getInjectionDuration(FloatEq(0.024f))).WillRepeatedly(Return(4.8f));
	engine->module<InjectorModelPrimary>().set(&im);

	engine->injectionEvents.addFuelEvents();

	// Cylinder 1: 4.8 ms = 192 degrees, start 531 - 192 = 339, 32 degrees (0.8 ms) earlier
	// than sequential mode's 371; the others as in sequential mode.
	EXPECT_NEAR(339, startAngle(0), 1e-3);
	EXPECT_NEAR(551, startAngle(1), 1e-3);
	EXPECT_NEAR(11, startAngle(2), 1e-3);
	EXPECT_NEAR(191, startAngle(3), 1e-3);
}

// SSI-TST-005: pulses leaving their window are counted, never shortened.
TEST(SiameseInjection, WindowCheckCountsViolations) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL_SIAMESE);
	selectMiniTables();
	setSiameseActive();
	setMiniWindows();
	setArrayValues(engine->engineState.injectionMass, 0.020f);

	NiceMock<MockInjectorModel2> im;
	ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(5.0f));
	engine->module<InjectorModelPrimary>().set(&im);
	engine->injectionEvents.addFuelEvents();

	// 5 ms = 200 degrees: table 1 starts at 331, table 2 at 381, 20 degrees before their windows.
	for (int cycle = 0; cycle < 10; cycle++) {
		injectOneCycle();
	}
	EXPECT_EQ(20, engine->outputChannels.injectionWindowViolations[0]);
	EXPECT_EQ(20, engine->outputChannels.injectionWindowViolations[1]);
	EXPECT_EQ(0, engine->outputChannels.injectionEndError[0]);
	EXPECT_EQ(0, engine->outputChannels.injectionEndError[1]);

	// The pulses were scheduled unchanged: the last queued action closes an injector 5 ms after the opens.
	auto close = engine->scheduler.getForUnitTest(engine->scheduler.size() - 1);
	EXPECT_EQ(getTimeNowNt() + MS2NT(5), close->getMomentNt());

	// 4 ms = 160 degrees fits: starts 371 and 421, ends exactly at the window ends.
	ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(4.0f));
	engine->injectionEvents.addFuelEvents();
	engine->outputChannels.injectionWindowViolations[0] = 0;
	engine->outputChannels.injectionWindowViolations[1] = 0;
	injectOneCycle();
	EXPECT_EQ(0, engine->outputChannels.injectionWindowViolations[0]);
	EXPECT_EQ(0, engine->outputChannels.injectionWindowViolations[1]);
}

// SSI-REQ-008: a pulse that runs once around the cycle back into its window still counts as outside.
TEST(SiameseInjection, WindowCheckLongPulseWrapping) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL_SIAMESE);
	engineConfiguration->injectionTimingMode = InjectionTimingMode::Start;
	setArrayValues(engineConfiguration->injectionPhaseSelect, 0);
	setSiameseActive();
	setMiniWindows();
	setArrayValues(engine->engineState.injectionMass, 0.020f);

	NiceMock<MockInjectorModel2> im;
	engine->module<InjectorModelPrimary>().set(&im);

	// Start 521 (170 into the 351 + 180 window), 13.75 ms = 550 degrees: ends at 1071 = 351, on the window start.
	engine->engineState.injectionOffset = 521;
	ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(13.75f));
	engine->injectionEvents.addFuelEvents();
	injectOneCycle();
	EXPECT_EQ(4, engine->outputChannels.injectionWindowViolations[0]);

	// Control: start 400, 3 ms = 120 degrees, ends 520, inside.
	engine->engineState.injectionOffset = 400;
	ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(3.0f));
	engine->injectionEvents.addFuelEvents();
	engine->outputChannels.injectionWindowViolations[0] = 0;
	injectOneCycle();
	EXPECT_EQ(0, engine->outputChannels.injectionWindowViolations[0]);
}

// SSI-IF-002: a pulse longer than the one its start angle was planned with ends later.
TEST(SiameseInjection, EndErrorFromPulseChange) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL_SIAMESE);
	selectMiniTables();
	setSiameseActive();
	setArrayValues(engine->engineState.injectionMass, 0.020f);

	StrictMock<MockInjectorModel2> im;
	EXPECT_CALL(im, getInjectionDuration(_)).WillOnce(Return(4.0f)).WillOnce(Return(4.5f));
	engine->module<InjectorModelPrimary>().set(&im);

	auto& event = engine->injectionEvents.elements[0];
	ASSERT_TRUE(event.update());
	float start = event.injectionStartAngle;
	event.onTriggerTooth(getTimeNowNt(), start, start + 1);

	// 0.5 ms longer = 20 degrees later, reported for table 2 (cylinder 1)
	EXPECT_EQ(20, engine->outputChannels.injectionEndError[1]);
	EXPECT_EQ(0, engine->outputChannels.injectionEndError[0]);
}

// SSI-TST-004, SSI-TST-006: mode state, configuration check and published phase values.
TEST(SiameseInjection, StateAndConfigurationCheck) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL_SIAMESE);
	selectMiniTables();
	setTable(config->injectionPhase2, -139);
	engine->engineState.injectionOffset = 531;

	engine->engineState.updateSiameseInjection(3000, 50);
	EXPECT_EQ(SiameseInjectionState::Active, engine->engineState.siameseInjectionState);
	EXPECT_NEAR(581, engine->engineState.injectionOffset2, 1e-3);
	EXPECT_EQ(1, engine->outputChannels.siameseInjectionState);
	EXPECT_EQ(-189, engine->outputChannels.injectionPhaseValue[0]);
	EXPECT_EQ(-139, engine->outputChannels.injectionPhaseValue[1]);

	// A selection other than table 1 or 2 makes the mode inject as sequential.
	engineConfiguration->injectionPhaseSelect[1] = 2;
	engine->engineState.updateSiameseInjection(3000, 50);
	EXPECT_EQ(SiameseInjectionState::ConfigurationError, engine->engineState.siameseInjectionState);
	EXPECT_EQ(2, engine->outputChannels.siameseInjectionState);
	EXPECT_TRUE(engine->engineState.warnings.isWarningNow(ObdCode::CUSTOM_ERR_INVALID_INJECTION_MODE));

	StrictMock<MockInjectorModel2> im;
	engine->module<InjectorModelPrimary>().set(&im);
	engine->engineState.injectionDuration = 4;
	engine->injectionEvents.addFuelEvents();
	EXPECT_NEAR(371, startAngle(0), 1e-3);
	EXPECT_NEAR(551, startAngle(1), 1e-3);
	EXPECT_NEAR(11, startAngle(2), 1e-3);
	EXPECT_NEAR(191, startAngle(3), 1e-3);
	EXPECT_EQ(1u << 0, engine->injectionEvents.elements[0].calculateInjectorOutputMask());

	// So does a window length outside 1..360 with the window check on.
	engineConfiguration->injectionPhaseSelect[1] = 0;
	engineConfiguration->injectionWindowCheck = true;
	engineConfiguration->injectionWindowLength[0] = 0;
	engineConfiguration->injectionWindowLength[1] = 180;
	engine->engineState.updateSiameseInjection(3000, 50);
	EXPECT_EQ(SiameseInjectionState::ConfigurationError, engine->engineState.siameseInjectionState);

	// Any other current mode: not selected, outputs cleared.
	engineConfiguration->injectionMode = IM_SEQUENTIAL;
	engine->engineState.updateSiameseInjection(3000, 50);
	EXPECT_EQ(SiameseInjectionState::NotSelected, engine->engineState.siameseInjectionState);
	EXPECT_EQ(0, engine->outputChannels.siameseInjectionState);
	EXPECT_EQ(0, engine->outputChannels.injectionPhaseValue[0]);
	EXPECT_EQ(0, engine->outputChannels.injectionPhaseValue[1]);
}

// SSI-TST-012: the mode injects as sequential for any cylinder count.
TEST(SiameseInjection, InjectsAsSequential) {
	const std::pair<size_t, firing_order_e> engines[] = {
		{ 1, FO_1 }, { 2, FO_1_2 }, { 4, FO_1_3_4_2 }, { 6, FO_1_5_3_6_2_4 }, { 8, FO_1_8_4_3_6_5_7_2 },
	};
	for (auto [count, order] : engines) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		engineConfiguration->cylindersCount = count;
		engineConfiguration->firingOrder = order;
		engineConfiguration->injectionTimingMode = InjectionTimingMode::Start;
		engine->rpmCalculator.oneDegreeUs = OneDegreeUs;
		engine->engineState.shouldUpdateInjectionTiming = true;
		engine->engineState.injectionOffset = 100;

		engineConfiguration->injectionMode = IM_SEQUENTIAL;
		engine->injectionEvents.addFuelEvents();
		CylinderMask sequentialMasks[MAX_CYLINDER_COUNT];
		float sequentialAngles[MAX_CYLINDER_COUNT];
		for (size_t i = 0; i < count; i++) {
			sequentialMasks[i] = engine->injectionEvents.elements[i].calculateInjectorOutputMask();
			sequentialAngles[i] = startAngle(i);
		}
		float sequentialMultiplier = getInjectionModeDurationMultiplier();

		NiceMock<MockInjectorModel2> im;
		ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(4.0f));
		engine->module<InjectorModelPrimary>().set(&im);
		engineConfiguration->injectionMode = IM_SEQUENTIAL_SIAMESE;
		setArrayValues(engineConfiguration->injectionPhaseSelect, 0);
		engine->engineState.injectionOffset2 = 100;
		engine->engineState.siameseInjectionState = SiameseInjectionState::Active;
		engine->injectionEvents.addFuelEvents();

		EXPECT_EQ(getNumberOfInjections(IM_SEQUENTIAL), getNumberOfInjections(IM_SEQUENTIAL_SIAMESE)) << count;
		EXPECT_EQ(sequentialMultiplier, getInjectionModeDurationMultiplier()) << count;
		for (size_t i = 0; i < count; i++) {
			EXPECT_EQ(sequentialMasks[i], engine->injectionEvents.elements[i].calculateInjectorOutputMask()) << count << " " << i;
			EXPECT_NEAR(sequentialAngles[i], startAngle(i), 1e-3) << count << " " << i;
		}
	}
}

// SSI-TST-011: no cylinder count or grouping is assumed; six cylinders, two of them on table 2.
TEST(SiameseInjection, SixCylinderSelection) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->cylindersCount = 6;
	engineConfiguration->firingOrder = FO_1_5_3_6_2_4;
	engineConfiguration->injectionMode = IM_SEQUENTIAL_SIAMESE;
	engineConfiguration->injectionTimingMode = InjectionTimingMode::Start;
	engine->rpmCalculator.oneDegreeUs = OneDegreeUs;
	engine->engineState.shouldUpdateInjectionTiming = true;
	setArrayValues(engineConfiguration->injectionPhaseSelect, 0);
	// cylinders 2 and 5 on table 2
	engineConfiguration->injectionPhaseSelect[1] = 1;
	engineConfiguration->injectionPhaseSelect[4] = 1;
	engine->engineState.injectionOffset = 100;
	engine->engineState.injectionOffset2 = 150;
	engine->engineState.siameseInjectionState = SiameseInjectionState::Active;

	NiceMock<MockInjectorModel2> im;
	ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(4.0f));
	engine->module<InjectorModelPrimary>().set(&im);
	engine->injectionEvents.addFuelEvents();

	// Order 1-5-3-6-2-4, 120 degrees apart; Start timing has no pulse correction.
	EXPECT_NEAR(100, startAngle(0), 1e-3); // cylinder 1
	EXPECT_NEAR(270, startAngle(1), 1e-3); // cylinder 5, table 2
	EXPECT_NEAR(340, startAngle(2), 1e-3); // cylinder 3
	EXPECT_NEAR(460, startAngle(3), 1e-3); // cylinder 6
	EXPECT_NEAR(630, startAngle(4), 1e-3); // cylinder 2, table 2
	EXPECT_NEAR(700, startAngle(5), 1e-3); // cylinder 4
}

// SSI-TST-007: with timing frozen at high duty, a selection change does not move the start angles.
TEST(SiameseInjection, FrozenTimingIgnoresSelectionChange) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupFourCylinderEndTiming(IM_SEQUENTIAL_SIAMESE);
	setArrayValues(engineConfiguration->injectionPhaseSelect, 0);
	setSiameseActive();
	setArrayValues(engine->engineState.injectionMass, 0.020f);

	NiceMock<MockInjectorModel2> im;
	ON_CALL(im, getInjectionDuration(_)).WillByDefault(Return(4.0f));
	engine->module<InjectorModelPrimary>().set(&im);
	engine->injectionEvents.addFuelEvents();
	EXPECT_NEAR(371, startAngle(0), 1e-3);

	engine->engineState.shouldUpdateInjectionTiming = false;
	selectMiniTables();
	engine->injectionEvents.addFuelEvents();
	EXPECT_NEAR(371, startAngle(0), 1e-3);

	engine->engineState.shouldUpdateInjectionTiming = true;
	engine->injectionEvents.addFuelEvents();
	EXPECT_NEAR(421, startAngle(0), 1e-3);
}
namespace {

void doRevolution(EngineTestHelper& eth, int periodMs) {
	float halfToothTime = (periodMs / 6.0f) / 2;

	eth.smartFireRise(halfToothTime);
	eth.fireFall(halfToothTime);
	eth.smartFireRise(halfToothTime);
	eth.fireFall(halfToothTime);
	eth.smartFireRise(halfToothTime);
	eth.fireFall(halfToothTime);

	// now missing tooth
	eth.smartFireRise(halfToothTime);
	eth.fireFall(3 * halfToothTime);

	// This tooth is the sync point!
	eth.smartFireRise(halfToothTime);
	eth.fireFall(halfToothTime);
}

} // namespace

// SSI-TST-007: batch cranking hands over to sequential siamese running without stuck or overlapping injectors.
TEST(SiameseInjection, CrankingToRunningTransition) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engine->tdcMarkEnabled = false;
	setupSimpleTestEngineWithMafAndTT_ONE_trigger(&eth, IM_SEQUENTIAL_SIAMESE);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(_, _))
		.WillRepeatedly(Return(AirmassResult{0.1008f, 50.0f}));

	engineConfiguration->trigger.customTotalToothCount = 6;
	engineConfiguration->trigger.customSkippedToothCount = 1;
	eth.setTriggerType(trigger_type_e::TT_TOOTHED_WHEEL);
	setCamOperationMode();
	engineConfiguration->isFasterEngineSpinUpEnabled = true;

	setTable(config->injectionPhase, -189.0f);
	setTable(config->injectionPhase2, -139.0f);
	selectMiniTables();
	setArrayValues(config->crankingFuelCoef, 1.0f);
	engineConfiguration->globalTriggerAngleOffset = 20;
	setTable(config->crankingCycleBaseFuel, 213.6);
	engineConfiguration->cranking.rpm = 501;
	engineConfiguration->crankingInjectionMode = IM_BATCH;

	doRevolution(eth, 240);
	EXPECT_EQ(SiameseInjectionState::NotSelected, engine->engineState.siameseInjectionState);

	uint32_t injectionsBeforeRunning = engine->engineState.fuelInjectionCounter;
	for (size_t i = 0; i < 10; i++) {
		doRevolution(eth, 150);
		// at most the pulse in progress is open on any injector
		for (size_t pin = 0; pin < 4; pin++) {
			EXPECT_LE(enginePins.injectors[pin].getOverlappingCounter(), 1) << i << " " << pin;
		}
	}

	EXPECT_EQ(SiameseInjectionState::Active, engine->engineState.siameseInjectionState);
	// 10 revolutions = 5 cycles; at least 4 cycles of 4 sequential pulses after the hand-over
	EXPECT_GE(engine->engineState.fuelInjectionCounter - injectionsBeforeRunning, 16u);
	// No more teeth: let every scheduled pulse close, then no injector may remain open.
	eth.moveTimeForwardUs(100000);
	eth.executeActions();
	for (size_t i = 0; i < 4; i++) {
		EXPECT_EQ(enginePins.injectors[i].getOverlappingCounter(), 0) << i;
		EXPECT_EQ(1u << getCylinderNumberAtIndex(i), engine->injectionEvents.elements[i].calculateInjectorOutputMask()) << i;
	}
}

// Like Sequential, Sequential siamese injects in batch until the cam gives the engine phase:
// pulses timed off a guessed phase land 360 degrees away from their window half the time.
TEST(SiameseInjection, BatchUntilPhaseSync) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->injectionMode = IM_SEQUENTIAL_SIAMESE;
	engineConfiguration->crankingInjectionMode = IM_SEQUENTIAL_SIAMESE;
	engineConfiguration->cranking.rpm = 500;
	engine->rpmCalculator.setRpmValue(1000);
	setArrayValues(engineConfiguration->injectionPhaseSelect, 0);

	auto& decoder = engine->triggerCentral.triggerState;
	decoder.setNeedsDisambiguation(true, /*expectDisambiguation*/ true);
	ASSERT_FALSE(decoder.hasSynchronizedPhase());

	EXPECT_EQ(IM_BATCH, getCurrentInjectionMode());
	engine->engineState.updateSiameseInjection(1000, 50);
	EXPECT_EQ(SiameseInjectionState::NotSelected, engine->engineState.siameseInjectionState);

	// cam syncs: sequential siamese right away
	decoder.syncEnginePhase(/*divider*/ 2, /*remainder*/ 0, /*engineCycle*/ 720);
	ASSERT_TRUE(decoder.hasSynchronizedPhase());
	EXPECT_EQ(IM_SEQUENTIAL_SIAMESE, getCurrentInjectionMode());
	engine->engineState.updateSiameseInjection(1000, 50);
	EXPECT_EQ(SiameseInjectionState::Active, engine->engineState.siameseInjectionState);

	// phase lost on a trigger error: back to batch until the cam syncs again
	decoder.onTriggerError();
	EXPECT_EQ(IM_BATCH, getCurrentInjectionMode());

	// without a cam input phase never arrives: sequential siamese as configured
	decoder.setNeedsDisambiguation(true, /*expectDisambiguation*/ false);
	EXPECT_EQ(IM_SEQUENTIAL_SIAMESE, getCurrentInjectionMode());
}