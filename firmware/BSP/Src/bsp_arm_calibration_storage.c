#include "bsp_arm_calibration_storage.h"

#include <stddef.h>

#include "arm_calibration_persistence.h"
#include "stm32f10x_flash.h"

#define ARM_CALIBRATION_STORAGE_PAGE_ADDRESS 0x0800F800u
#define ARM_CALIBRATION_STORAGE_PAGE_SIZE_BYTES 1024u
#define ARM_CALIBRATION_STORAGE_RECORD_COUNT \
    (ARM_CALIBRATION_STORAGE_PAGE_SIZE_BYTES / \
     (ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS * sizeof(uint16_t)))

static const volatile uint16_t *storage_words(void)
{
    return (const volatile uint16_t *)ARM_CALIBRATION_STORAGE_PAGE_ADDRESS;
}

static bool record_is_erased(const volatile uint16_t *record)
{
    size_t index;

    for (index = 0u; index < ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS; ++index) {
        if (record[index] != 0xFFFFu) {
            return false;
        }
    }
    return true;
}

static bool program_record(size_t record_index, int16_t shoulder_offset_tenths,
                           int16_t elbow_offset_tenths, uint16_t sequence)
{
    uint16_t words[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS];
    uint32_t address = ARM_CALIBRATION_STORAGE_PAGE_ADDRESS +
        (uint32_t)(record_index * ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS *
                   sizeof(uint16_t));
    size_t index;

    arm_calibration_persistence_encode(shoulder_offset_tenths, elbow_offset_tenths,
                                       sequence, words);
    for (index = 0u; index < ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS; ++index) {
        if (FLASH_ProgramHalfWord(address + (uint32_t)(index * sizeof(uint16_t)),
                                  words[index]) != FLASH_COMPLETE) {
            return false;
        }
    }
    return true;
}

bool bsp_arm_calibration_storage_load(int16_t *shoulder_offset_tenths,
                                      int16_t *elbow_offset_tenths)
{
    uint16_t sequence;

    return arm_calibration_persistence_find_latest((const uint16_t *)storage_words(),
                                                   ARM_CALIBRATION_STORAGE_RECORD_COUNT,
                                                   shoulder_offset_tenths,
                                                   elbow_offset_tenths, &sequence);
}

bool bsp_arm_calibration_storage_save(int16_t shoulder_offset_tenths,
                                      int16_t elbow_offset_tenths)
{
    const volatile uint16_t *page = storage_words();
    int16_t latest_shoulder_offset_tenths;
    int16_t latest_elbow_offset_tenths;
    uint16_t latest_sequence;
    bool has_latest;
    bool result;
    size_t index;

    has_latest = arm_calibration_persistence_find_latest(
        (const uint16_t *)page, ARM_CALIBRATION_STORAGE_RECORD_COUNT,
        &latest_shoulder_offset_tenths, &latest_elbow_offset_tenths, &latest_sequence);
    if (has_latest && latest_shoulder_offset_tenths == shoulder_offset_tenths &&
        latest_elbow_offset_tenths == elbow_offset_tenths) {
        return true;
    }

    for (index = 0u; index < ARM_CALIBRATION_STORAGE_RECORD_COUNT; ++index) {
        if (record_is_erased(
                &page[index * ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS])) {
            break;
        }
    }

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    if (index == ARM_CALIBRATION_STORAGE_RECORD_COUNT) {
        if (FLASH_ErasePage(ARM_CALIBRATION_STORAGE_PAGE_ADDRESS) != FLASH_COMPLETE) {
            FLASH_Lock();
            return false;
        }
        index = 0u;
        has_latest = false;
    }

    result = program_record(index, shoulder_offset_tenths, elbow_offset_tenths,
                            has_latest ? (uint16_t)(latest_sequence + 1u) : 0u);
    FLASH_Lock();
    return result;
}
