#pragma once

#include <cstdint>
#include <cstddef>

using uint = unsigned int;
struct spi_inst_t {};
extern spi_inst_t vendor_spi;
inline spi_inst_t *const spi0 = &vendor_spi;
constexpr uint SPI_CPOL_0 = 0;
constexpr uint SPI_CPHA_0 = 0;
constexpr uint SPI_MSB_FIRST = 0;
uint spi_init(spi_inst_t *, uint32_t);
void spi_set_format(spi_inst_t *, uint, uint, uint, uint);
int spi_write_blocking(spi_inst_t *, const uint8_t *, size_t);
int spi_read_blocking(spi_inst_t *, uint8_t, uint8_t *, size_t);
