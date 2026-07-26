#include "bsp_lift_storage.h"

#include <stddef.h>

#include "lift_persistence.h"
#include "stm32f10x_flash.h"

#define LIFT_STORAGE_PAGE_ADDRESS 0x0800FC00u
#define LIFT_STORAGE_PAGE_SIZE_BYTES 1024u
#define LIFT_STORAGE_RECORD_COUNT \
    (LIFT_STORAGE_PAGE_SIZE_BYTES / (LIFT_PERSISTENCE_RECORD_WORDS * sizeof(uint16_t)))

static const volatile uint16_t *storage_words(void)
{
    return (const volatile uint16_t *)LIFT_STORAGE_PAGE_ADDRESS;
}

static bool record_is_erased(const volatile uint16_t *record)
{
    size_t index;

    for (index = 0u; index < LIFT_PERSISTENCE_RECORD_WORDS; ++index) {
        if (record[index] != 0xFFFFu) {
            return false;
        }
    }
    return true;
}

static bool program_record(size_t record_index, uint16_t pulse_us, uint16_t sequence)
{
    uint16_t words[LIFT_PERSISTENCE_RECORD_WORDS];
    size_t index;
    uint32_t address = LIFT_STORAGE_PAGE_ADDRESS +
        (uint32_t)(record_index * LIFT_PERSISTENCE_RECORD_WORDS * sizeof(uint16_t));

    lift_persistence_encode(pulse_us, sequence, words);
    for (index = 0u; index < LIFT_PERSISTENCE_RECORD_WORDS; ++index) {
        if (FLASH_ProgramHalfWord(address + (uint32_t)(index * sizeof(uint16_t)),
                                  words[index]) != FLASH_COMPLETE) {
            return false;
        }
    }
    return true;
}

bool bsp_lift_storage_load(uint16_t *target_pulse_us)
{
    const volatile uint16_t *page = storage_words();
    uint16_t sequence;

    return lift_persistence_find_latest((const uint16_t *)page,
                                        LIFT_STORAGE_RECORD_COUNT,
                                        target_pulse_us, &sequence);
}

bool bsp_lift_storage_save(uint16_t target_pulse_us)
{
    const volatile uint16_t *page = storage_words();
    uint16_t latest_pulse_us;
    uint16_t latest_sequence;
    size_t index;
    bool result;
    bool has_latest;

    has_latest = lift_persistence_find_latest((const uint16_t *)page,
                                              LIFT_STORAGE_RECORD_COUNT,
                                              &latest_pulse_us, &latest_sequence);
    if (has_latest && latest_pulse_us == target_pulse_us) {
        return true;
    }

    for (index = 0u; index < LIFT_STORAGE_RECORD_COUNT; ++index) {
        const volatile uint16_t *record =
            &page[index * LIFT_PERSISTENCE_RECORD_WORDS];

        if (record_is_erased(record)) {
            break;
        }
    }

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    if (index == LIFT_STORAGE_RECORD_COUNT) {
        if (FLASH_ErasePage(LIFT_STORAGE_PAGE_ADDRESS) != FLASH_COMPLETE) {
            FLASH_Lock();
            return false;
        }
        index = 0u;
        has_latest = false;
    }

    result = program_record(index, target_pulse_us,
                            has_latest ? (uint16_t)(latest_sequence + 1u) : 0u);
    FLASH_Lock();
    return result;
}
