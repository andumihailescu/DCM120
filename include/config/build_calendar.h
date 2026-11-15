#pragma once

#include <cstdint>

// Kept locally in each ECU so standalone checkouts remain buildable.
// Override with a compiler date string such as "Nov 14 2026" for a reproducible
// build; otherwise the compiler's local build date is used, never a runtime RTC.
#ifndef TT02_BUILD_DATE
#define TT02_BUILD_DATE __DATE__
#endif

namespace BuildCalendar
{
struct IsoDate
{
    uint16_t year;
    uint8_t week;
};

constexpr bool isLeapYear(uint16_t year)
{
    return (year % 4U == 0U) &&
           ((year % 100U != 0U) || (year % 400U == 0U));
}

constexpr uint16_t dayOfYear(uint16_t year, uint8_t month, uint8_t day)
{
    constexpr uint8_t monthLengths[] = {31U, 28U, 31U, 30U, 31U, 30U,
                                      31U, 31U, 30U, 31U, 30U, 31U};
    uint16_t ordinal = day;
    for (uint8_t index = 1U; index < month; ++index)
    {
        ordinal = static_cast<uint16_t>(ordinal + monthLengths[index - 1U]);
    }
    if (month > 2U && isLeapYear(year))
    {
        ++ordinal;
    }
    return ordinal;
}

constexpr uint8_t weekday(uint16_t year, uint16_t ordinal)
{
    // Gregorian 0001-01-01 was Monday; return Monday=1 through Sunday=7.
    const uint32_t previousYear = static_cast<uint32_t>(year) - 1U;
    const uint32_t days = 365U * previousYear + previousYear / 4U -
                          previousYear / 100U + previousYear / 400U + ordinal - 1U;
    return static_cast<uint8_t>((days % 7U) + 1U);
}

constexpr uint8_t weeksInYear(uint16_t year)
{
    const uint8_t firstWeekday = weekday(year, 1U);
    return (firstWeekday == 4U || (firstWeekday == 3U && isLeapYear(year)))
               ? 53U : 52U;
}

// Inputs are a valid Gregorian date, as supplied by the compiler date string.
constexpr IsoDate isoDate(uint16_t year, uint8_t month, uint8_t day)
{
    const uint16_t ordinal = dayOfYear(year, month, day);
    const int week = (static_cast<int>(ordinal) -
                     static_cast<int>(weekday(year, ordinal)) + 10) / 7;
    if (week < 1)
    {
        const uint16_t previousYear = static_cast<uint16_t>(year - 1U);
        return {previousYear, weeksInYear(previousYear)};
    }
    if (week > static_cast<int>(weeksInYear(year)))
    {
        return {static_cast<uint16_t>(year + 1U), 1U};
    }
    return {year, static_cast<uint8_t>(week)};
}

constexpr uint8_t monthFromDate(const char (&date)[12])
{
    constexpr char monthNames[][4] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                     "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    for (uint8_t index = 0U; index < 12U; ++index)
    {
        if (date[0] == monthNames[index][0] &&
            date[1] == monthNames[index][1] &&
            date[2] == monthNames[index][2])
        {
            return static_cast<uint8_t>(index + 1U);
        }
    }
    return 0U;
}

constexpr uint16_t yearFromDate(const char (&date)[12])
{
    return static_cast<uint16_t>((date[7] - '0') * 1000 +
                                 (date[8] - '0') * 100 +
                                 (date[9] - '0') * 10 + date[10] - '0');
}

constexpr uint8_t dayFromDate(const char (&date)[12])
{
    return static_cast<uint8_t>((date[4] == ' ' ? 0 : date[4] - '0') * 10 +
                                date[5] - '0');
}

constexpr bool hasValidDateText(const char (&date)[12])
{
    if (date[3] != ' ' || date[6] != ' ' ||
        (date[4] != ' ' && (date[4] < '0' || date[4] > '9')) ||
        date[5] < '0' || date[5] > '9')
    {
        return false;
    }
    for (uint8_t index = 7U; index <= 10U; ++index)
    {
        if (date[index] < '0' || date[index] > '9')
        {
            return false;
        }
    }
    return true;
}

constexpr char Date[] = TT02_BUILD_DATE;
static_assert(hasValidDateText(Date), "Build date must use Mmm dd yyyy compiler syntax");
constexpr uint16_t CalendarYear = yearFromDate(Date);
constexpr uint8_t Month = monthFromDate(Date);
constexpr uint8_t Day = dayFromDate(Date);
static_assert(CalendarYear >= 2000U && CalendarYear <= 2099U, "Build year must be 2000..2099");
static_assert(Month >= 1U && Month <= 12U, "Build month must be recognized");
static_assert(Day >= 1U && Day <= 31U, "Build day must be valid");
static_assert(Day <= dayOfYear(CalendarYear, static_cast<uint8_t>(Month + 1U), 1U) -
                    dayOfYear(CalendarYear, Month, 1U), "Build day must exist in this month");
constexpr IsoDate Build = isoDate(CalendarYear, Month, Day);
static_assert(Build.year >= 2000U && Build.year <= 2099U, "ISO build year must fit the version contract");
constexpr uint8_t Week = Build.week;
constexpr uint16_t Year = Build.year;
constexpr uint8_t YearShort = static_cast<uint8_t>(Year % 100U);
}
