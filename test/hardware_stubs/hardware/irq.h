#pragma once

inline constexpr unsigned int IO_IRQ_BANK0 = 21u;

namespace FakeHardware
{
    inline bool gpioBankIrqEnabled = false;
}

inline void irq_set_enabled(unsigned int irq, bool enabled)
{
    if (irq == IO_IRQ_BANK0)
    {
        FakeHardware::gpioBankIrqEnabled = enabled;
    }
}
