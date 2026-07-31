#include "bsp_paper_calibration_storage.h"

#include <stddef.h>
#include <string.h>

#include "stm32f10x_flash.h"

#define PAPER_STORAGE_PAGE_ADDRESS 0x0800F400u
#define PAPER_STORAGE_PAGE_SIZE_BYTES 1024u
#define PAPER_STORAGE_RECORD_COUNT \
    (PAPER_STORAGE_PAGE_SIZE_BYTES / \
     (PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS * sizeof(uint16_t)))

static const volatile uint16_t *storage_words(void)
{
    return (const volatile uint16_t *)PAPER_STORAGE_PAGE_ADDRESS;
}

static bool record_is_erased(const volatile uint16_t *record)
{
    size_t index;

    for (index = 0u; index < PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS; ++index) {
        if (record[index] != 0xFFFFu) {
            return false;
        }
    }
    return true;
}

static bool load_latest(paper_calibration_record_t *record,
                        size_t *record_index)
{
    const volatile uint16_t *page = storage_words();
    paper_calibration_record_t candidate;
    size_t index;
    bool found = false;

    for (index = 0u; index < PAPER_STORAGE_RECORD_COUNT; ++index) {
        if (paper_calibration_persistence_decode(
                (const uint16_t *)&page[index *
                    PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS],
                &candidate)) {
            if (!found || (uint16_t)(candidate.sequence - record->sequence) < 0x8000u) {
                *record = candidate;
                if (record_index != NULL) {
                    *record_index = index;
                }
                found = true;
            }
        }
    }
    return found;
}

bool bsp_paper_calibration_storage_load(paper_calibration_record_t *record)
{
    if (record == NULL) {
        return false;
    }
    memset(record, 0, sizeof(*record));
    return load_latest(record, NULL);
}

bool bsp_paper_calibration_storage_save(const paper_calibration_record_t *record)
{
    const volatile uint16_t *page = storage_words();
    paper_calibration_record_t encoded_record;
    paper_calibration_record_t latest = {0};
    uint16_t words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS];
    size_t index;
    size_t word_index;
    uint32_t address;
    bool has_latest;
    bool success = true;

    if (record == NULL) {
        return false;
    }
    encoded_record = *record;
    has_latest = load_latest(&latest, NULL);
    encoded_record.sequence = has_latest ? (uint16_t)(latest.sequence + 1u) : 0u;
    paper_calibration_persistence_encode(&encoded_record, words);

    for (index = 0u; index < PAPER_STORAGE_RECORD_COUNT; ++index) {
        if (record_is_erased(&page[index *
                             PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS])) {
            break;
        }
    }

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    if (index == PAPER_STORAGE_RECORD_COUNT) {
        if (FLASH_ErasePage(PAPER_STORAGE_PAGE_ADDRESS) != FLASH_COMPLETE) {
            FLASH_Lock();
            return false;
        }
        index = 0u;
    }

    address = PAPER_STORAGE_PAGE_ADDRESS +
        (uint32_t)(index * PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS *
                   sizeof(uint16_t));
    for (word_index = 0u;
         word_index < PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS;
         ++word_index) {
        if (FLASH_ProgramHalfWord(address +
                                  (uint32_t)(word_index * sizeof(uint16_t)),
                                  words[word_index]) != FLASH_COMPLETE) {
            success = false;
            break;
        }
    }
    FLASH_Lock();
    return success;
}

bool bsp_paper_calibration_storage_clear(void)
{
    bool success;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    success = FLASH_ErasePage(PAPER_STORAGE_PAGE_ADDRESS) == FLASH_COMPLETE;
    FLASH_Lock();
    return success;
}
