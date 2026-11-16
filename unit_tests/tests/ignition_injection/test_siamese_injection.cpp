/*
 * @file test_siamese_injection.cpp
 *
 * Injection start angles in sequential mode, the reference for the sequential siamese mode.
 */

#include "pch.h"
#include "injector_model.h"

using ::testing::StrictMock;

namespace {

// 25 us per crank degree: 1 ms of injector pulse spans 40 crank degrees.
constexpr float OneDegreeUs = 25;

// Four cylinders, firing order 1-3-4-2, End-of-injection timing, timing not frozen.
void setupFourCylinderEndTiming(injection_mode_e mode) {
	engineConfiguration->cylindersCount = 4;
	engineConfiguration->firingOrder = FO_1_3_4_2;
	engineConfiguration->injectionMode = mode;
	engineConfiguration->injectionTimingMode = InjectionTimingMode::End;
	engine->rpmCalculator.oneDegreeUs = OneDegreeUs;
	engine->engineState.shouldUpdateInjectionTiming = true;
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
