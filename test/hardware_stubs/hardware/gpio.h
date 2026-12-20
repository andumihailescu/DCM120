#pragma once
#include <cstdint>
using uint = unsigned int;
inline constexpr bool GPIO_IN = false;
inline constexpr bool GPIO_OUT = true;
inline constexpr uint GPIO_FUNC_PWM = 4;
inline constexpr std::uint32_t GPIO_IRQ_EDGE_FALL = 4;
inline constexpr std::uint32_t GPIO_IRQ_EDGE_RISE = 8;
using gpio_irq_callback_t = void (*)(uint, std::uint32_t);
namespace FakeHardware
{
    inline gpio_irq_callback_t irqCallback = nullptr;
    inline void (*rawIrqHandler)() = nullptr;
    inline uint rawIrqPin = 0;
    inline std::uint32_t gpioIrqMask[30]{};
    inline std::uint32_t gpioIrqEvents[30]{};
    inline bool (*gpioReadOverride)(uint) = nullptr;
    inline std::uint32_t nowUs = 0;
    inline std::uint64_t nowUs64 = 0;
    inline bool useTime64 = false;
    inline std::uint32_t levels[16][2]{};
    inline bool gpioLevels[30]{};
    inline bool gpioDirections[30]{};
    inline unsigned int gpioWrites[30]{};
}
inline void gpio_init(uint pin) { FakeHardware::gpioDirections[pin] = GPIO_IN; }
inline void gpio_set_dir(uint pin, bool out) { FakeHardware::gpioDirections[pin] = out; }
inline void gpio_pull_down(uint) {}
inline void gpio_pull_up(uint pin) { FakeHardware::gpioLevels[pin] = true; }
inline void gpio_disable_pulls(uint) {}
inline bool gpio_get(uint pin)
{
    return FakeHardware::gpioReadOverride != nullptr ?
        FakeHardware::gpioReadOverride(pin) : FakeHardware::gpioLevels[pin];
}
inline void gpio_set_irq_enabled(uint pin, std::uint32_t mask, bool enabled)
{
    if (enabled)
    {
        FakeHardware::gpioIrqMask[pin] |= mask;
    }
    else
    {
        FakeHardware::gpioIrqMask[pin] &= ~mask;
    }
}
inline std::uint32_t gpio_get_irq_event_mask(uint pin)
{
    return FakeHardware::gpioIrqMask[pin] & FakeHardware::gpioIrqEvents[pin];
}
inline void gpio_acknowledge_irq(uint pin, std::uint32_t mask)
{
    FakeHardware::gpioIrqEvents[pin] &= ~mask;
}
inline void gpio_add_raw_irq_handler(uint pin, void (*handler)())
{
    FakeHardware::rawIrqPin = pin;
    FakeHardware::rawIrqHandler = handler;
}
inline void gpio_put(uint pin, bool value)
{
    FakeHardware::gpioLevels[pin] = value;
    ++FakeHardware::gpioWrites[pin];
}
inline void gpio_set_function(uint, uint) {}
inline void gpio_set_irq_enabled_with_callback(
    uint, std::uint32_t, bool, gpio_irq_callback_t callback)
{
    FakeHardware::irqCallback = callback;
}
