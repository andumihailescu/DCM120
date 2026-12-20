#include <cstdint>
#include <iostream>
#include "hardware/sync.h"
#include "config/dcm120_config.h"
#include "app/drive_controller.h"
#include "drivers/pwm_input.h"
#include "app/throttle_input_validation.h"

namespace
{
    constexpr uint PwmTestPin = 15u;
    constexpr uint32_t PwmTestTimeoutUs = 100000u;
    int failures = 0;
    int captureFailures = 0;
    void check(bool condition, const char *description)
    {
        if (!condition)
        {
            ++failures;
            std::cerr << "FAIL: " << description << '\n';
        }
    }
    void checkCapture(bool condition, const char *description)
    {
        if (!condition)
        {
            ++captureFailures;
        }
        check(condition, description);
    }
    void edge(std::uint32_t time, std::uint32_t events)
    {
        FakeHardware::nowUs = time;
        FakeHardware::irqCallback(PwmTestPin, events);
    }
    void pulse(std::uint32_t start, std::uint32_t width)
    {
        edge(start, GPIO_IRQ_EDGE_RISE);
        edge(start + width, GPIO_IRQ_EDGE_FALL);
    }
    std::uint16_t request(PwmInput &input, std::uint32_t now)
    {
        FakeHardware::nowUs = now;
        return ThrottleInputValidation::selectOutputPulse(
            input.sample(PwmTestTimeoutUs), now,
            PwmTestTimeoutUs,
            DCM120Config::RcPwm::NeutralPulseUs);
    }
    void testCaptureAndFailsafe()
    {
        // Real ISR and policy; electrical levels, IRQ latency and PWM latching
        // are not simulated by these API fakes.
        PwmInput input;
        check(input.init(PwmTestPin,
            DCM120Config::RcPwm::MinimumPulseUs,
            DCM120Config::RcPwm::MaximumPulseUs), "capture initialization");
        FakeHardware::interruptState = 1u;
        checkCapture(!input.sample(100000u).valid, "startup capture invalid");
        checkCapture(FakeHardware::interruptState == 1u,
            "snapshot restores previously disabled interrupts");
        FakeHardware::interruptState = 0u;
        (void)input.sample(100000u);
        checkCapture(FakeHardware::interruptState == 0u,
            "snapshot restores previously enabled interrupts");
        check(request(input, 0) == 1500, "startup without pulse is neutral");
        pulse(10000, 2000);
        checkCapture(input.sample(100000u).valid, "valid pulse marks capture valid");
        check(request(input, 12000) == 2000, "valid throttle capture");
        pulse(30000, 899);
        checkCapture(!input.sample(100000u).valid, "short pulse invalidates capture");
        check(request(input, 30899) == 1500, "short pulse immediately neutralizes prior throttle");
        pulse(50000, 2000);
        pulse(70000, 2101);
        checkCapture(!input.sample(100000u).valid, "long pulse invalidates capture");
        check(request(input, 72101) == 1500, "long pulse immediately neutralizes prior throttle");
        pulse(90000, 2000);
        edge(100000, GPIO_IRQ_EDGE_FALL);
        check(request(input, 100000) == 1500, "orphan falling edge neutralizes prior throttle");
        pulse(110000, 2000);
        edge(130000, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
        check(request(input, 130000) == 1500, "coalesced edge bits neutralize prior throttle");
        pulse(150000, 1734);
        check(request(input, 151734) == 1734, "clean pulse recovers after invalid input");
        check(request(input, 251734) == 1734, "last pulse accepted at current timeout boundary");
        check(request(input, 251735) == 1500, "missing pulses expire after current timeout boundary");
        pulse(300000, 900);
        check(request(input, 300900) == 900, "configured lower boundary accepted");
        pulse(320000, 2100);
        check(request(input, 322100) == 2100, "configured upper boundary accepted");
        edge(350000, GPIO_IRQ_EDGE_RISE);
        FakeHardware::nowUs = 352100;
        (void)input.sample(PwmTestTimeoutUs);
        edge(352100, GPIO_IRQ_EDGE_FALL);
        check(request(input, 352100) == 2100,
            "poll at maximum high width keeps boundary pulse capturable");
        pulse(0xFFFFFF00u, 1734);
        const std::uint32_t wrappedEnd = 0xFFFFFF00u + 1734u;
        check(request(input, wrappedEnd) == 1734, "capture width survives timer wrap");
        check(request(input, wrappedEnd + 100001u) == 1500, "timeout survives timer wrap");
        FakeHardware::nowUs = wrappedEnd + 100001u;
        (void)input.sample(PwmTestTimeoutUs);
        // Same low timer bits one complete 2^32 us later, with no new edges.
        FakeHardware::nowUs = wrappedEnd;
        checkCapture(!input.sample(100000u).valid,
            "expired capture stays invalid after a complete timer epoch");
        check(request(input, wrappedEnd) == 1500, "expired input never revives after a full timer wrap");
        pulse(5000, 1734);
        check(request(input, 6734) == 1734, "fresh pulse recovers after latched expiry");
        edge(10000, GPIO_IRQ_EDGE_RISE);
        FakeHardware::nowUs = 12101;
        (void)input.sample(PwmTestTimeoutUs);
        // A full-wrap-long HIGH must not look like a new 1734 us pulse.
        edge(11734, GPIO_IRQ_EDGE_FALL);
        checkCapture(!input.sample(100000u).valid,
            "observed overlong rise cannot synthesize a valid capture");
        check(request(input, 11734) == 1500,
            "stuck-high input cannot synthesize a valid pulse after timer wrap");
        pulse(20000, 1734);
        checkCapture(input.sample(100000u).valid,
            "clean pulse recovers capture after overlong rise");
        check(request(input, 21734) == 1734, "clean pulse recovers after stuck-high rejection");
    }
    void testDriveTransitions()
    {
        DriveController drive;
        check(drive.init(14, 13, 900, 1500, 2100, 20000), "real drive initialization");
        check(drive.mode() == DriveMode::Neutral && drive.throttlePulseUs() == 1500,
            "startup neutral");
        drive.setThrottleRequestUs(2000, 0);
        check(drive.throttlePulseUs() == 1500, "neutral inhibits full throttle");
        FakeHardware::nowUs = 100;
        drive.setMode(DriveMode::Forward);
        drive.setThrottleRequestUs(2000, 100);
        check(drive.throttlePulseUs() == 2000, "forward permits validated throttle");
        drive.setMode(DriveMode::Reverse);
        check(drive.throttlePulseUs() == 1500, "reverse request immediately queues neutral");
        drive.setThrottleRequestUs(2000, 20099);
        check(drive.direction() == MotorDirection::Forward && drive.throttlePulseUs() == 1500,
            "AUX unchanged before neutral guard ends");
        drive.setThrottleRequestUs(2000, 20100);
        check(drive.direction() == MotorDirection::Reverse && drive.throttlePulseUs() == 1500,
            "AUX changes with throttle inhibited");
        drive.setThrottleRequestUs(2000, 40099);
        check(drive.throttlePulseUs() == 1500, "settling guard holds until complete");
        FakeHardware::nowUs = 40099;
        drive.setMode(DriveMode::Reverse);
        drive.setThrottleRequestUs(2000, 40099);
        check(drive.throttlePulseUs() == 1500, "duplicate mode preserves settling guard");
        drive.setThrottleRequestUs(2000, 40100);
        check(drive.throttlePulseUs() == 2000 && !drive.transitionInProgress(),
            "reverse throttle resumes after both guards");
        FakeHardware::nowUs = 50000;
        drive.setMode(DriveMode::Neutral);
        drive.setThrottleRequestUs(2000, 70000);
        check(drive.direction() == MotorDirection::Forward && drive.throttlePulseUs() == 1500,
            "reverse to neutral guards AUX change");
        FakeHardware::nowUs = 71000;
        drive.setMode(DriveMode::Forward);
        drive.setThrottleRequestUs(2000, 89999);
        check(drive.throttlePulseUs() == 1500, "neutral to forward retains direction settling");
        drive.setThrottleRequestUs(2000, 90000);
        check(drive.throttlePulseUs() == 2000, "retained settling eventually releases");
        FakeHardware::nowUs = 100000;
        drive.setMode(DriveMode::Reverse);
        FakeHardware::nowUs = 110000;
        drive.setMode(DriveMode::Forward);
        drive.setThrottleRequestUs(2000, 110000);
        check(drive.direction() == MotorDirection::Forward && !drive.transitionInProgress(),
            "obsolete direction request cancels before AUX write");
        FakeHardware::nowUs = 0xFFFFFF00u;
        drive.setMode(DriveMode::Reverse);
        drive.setThrottleRequestUs(2000, 0xFFFFFF00u + 20000u);
        check(drive.direction() == MotorDirection::Reverse && drive.throttlePulseUs() == 1500,
            "direction guard survives timer wrap");
        drive.setThrottleRequestUs(2000, 0xFFFFFF00u + 40000u);
        check(drive.throttlePulseUs() == 2000, "settling guard survives timer wrap");
        drive.setThrottleRequestUs(0, 50000);
        check(FakeHardware::levels[7][0] == 900, "output clamps low request to configured bound");
        drive.setThrottleRequestUs(65535, 50000);
        check(FakeHardware::levels[7][0] == 2100, "output clamps high request to configured bound");
    }
}
int main()
{
    testCaptureAndFailsafe();
    const int outputFailures = failures;
    if (captureFailures == 0)
    {
        std::cout << "PASS: capture validity/expiry and saved-interrupt-state checks.\n";
    }
    std::cout << "Capture/output suite failures before drive checks: " << outputFailures
        << "; end-to-end neutral requires valid capture selection.\n";
    testDriveTransitions();
    if (failures == outputFailures)
    {
        std::cout << "PASS: real drive/output transition and clamp checks.\n";
    }
    if (failures == 0)
        std::cout << "All DCM120 native capture/drive safety tests passed.\n";
    return failures == 0 ? 0 : 1;
}
