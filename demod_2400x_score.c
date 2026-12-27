// Part of dump1090x's DEMOD_2400X demodulator, ported to readsb: dump1090-fa's
// message scoring and correction (mode_s.c, FlightAware, GPL-2.0-or-later)

#include "readsb.h"
#include "demod_2400x_score.h"

// is this message a long-form message with a DF that uses Parity/Interrogator?
static bool isLongPIMessage(const unsigned char *msg)
{
    const unsigned df = getbits((unsigned char *) msg, 1, 5);
    if (df == 17 || df == 18)
        return true;
    return false;
}

// is this message a short-form message with a DF that uses Parity/Interrogator?
static bool isShortPIMessage(const unsigned char *msg)
{
    const unsigned df = getbits((unsigned char *) msg, 1, 5);
    return (df == 11); // assume IID==0
}

#define UNCHECKED_SYNDROME 0xFFFFFFFFU

static int correctMessage(const unsigned char *in, unsigned char *out, uint32_t *short_syndrome, uint32_t *long_syndrome)
{
    // Possible DF values of the first byte of a message that could be a valid DF11/17/18
    // message after correction. See tools/df-correction-arrays.py for generator code.
    // This is used to shortcut message correction so that we don't bother computing a CRC over
    // messages that couldn't possibly become one of those message types.

    // These are bitsets, where the bit with value 1<<N represents a match for DF N
    static const uint32_t df_correctable_short[MODES_MAX_BITERRORS + 1] = {
        0x00000800, 0x08008e08, 0x08008e08
    };
    static const uint32_t df_correctable_long[MODES_MAX_BITERRORS + 1] = {
        0x00060000, 0x066f0006, 0x6fff066f
    };

    *short_syndrome = UNCHECKED_SYNDROME;
    *long_syndrome = UNCHECKED_SYNDROME;

    // Try to correct, including corrections to the initial 5 bit DF field
    // that determines message format

    const unsigned uncorrected_df = getbits((unsigned char *) in, 1, 5);
    const uint32_t df_bit = 1 << uncorrected_df;

    // Select the right bitset based on the maximum number of bit errors in the DF field that we could correct.
    // nb: strictly speaking, --no-fix-df doesn't _entirely_ disable correction of the DF field when nfix_crc == 2
    // (DF17 could be corrected to DF18 or vice versa), but it does disable the CPU hungry part of it.
    const unsigned fix_df_bits = (Modes.fixDF ? Modes.nfix_crc : 0);

    struct errorinfo *long_ei = NULL;
    if (df_correctable_long[fix_df_bits] & df_bit) {
        *long_syndrome = modesChecksum((uint8_t *) in, MODES_LONG_MSG_BITS);
        if (isLongPIMessage(in) && *long_syndrome == 0) {
            // DF17/18 message with correct checksum
            memcpy(out, in, MODES_LONG_MSG_BYTES);
            return 0;
        }

        long_ei = modesChecksumDiagnose(*long_syndrome, MODES_LONG_MSG_BITS);
    }

    struct errorinfo *short_ei = NULL;
    if (df_correctable_short[fix_df_bits] & df_bit) {
        *short_syndrome = modesChecksum((uint8_t *) in, MODES_SHORT_MSG_BITS);
        if (isShortPIMessage(in) && (*short_syndrome & 0xFFFF80) == 0) {
            // DF11 message with correct checksum
            // (low 7 bits may be IID)
            memcpy(out, in, MODES_SHORT_MSG_BYTES);
            return 0;
        }

        short_ei = modesChecksumDiagnose(*short_syndrome, MODES_SHORT_MSG_BITS); // assume IID == 0
    }

    // Might be a damaged DF11/17/18, or might be another message type that doesn't have a full CRC

    unsigned long_errors = (long_ei ? long_ei->errors : 999);
    unsigned short_errors = (short_ei ? short_ei->errors : 999);

    // If both 56-bit and 112-bit corrections are possible:
    //   try the correction with fewer error bits first
    //   if there's a tie, try the 112-bit version first

    if (long_ei && long_errors <= short_errors) {
        memcpy(out, in, MODES_LONG_MSG_BYTES);
        modesChecksumFix(out, long_ei);
        if (isLongPIMessage(out)) {
            // valid DF17/18 message after corrections
            return long_errors;
        }
    }

    // Don't try to correct >1 error in DF11 (see crc.c)
    if (short_ei && short_errors == 1) {
        memcpy(out, in, MODES_SHORT_MSG_BYTES);
        modesChecksumFix(out, short_ei);
        if (isShortPIMessage(out)) {
            // valid DF11 message after corrections
            return short_errors;
        }
    }

    if (long_ei && long_errors > short_errors) {
        memcpy(out, in, MODES_LONG_MSG_BYTES);
        modesChecksumFix(out, long_ei);
        if (isLongPIMessage(out)) {
            // valid DF17/18 message after corrections
            return long_errors;
        }
    }

    // Nothing more to try, we can't correct this one further
    memcpy(out, in, MODES_LONG_MSG_BYTES);
    return -1;
}

// Score how plausible this ModeS message looks.
// The more positive, the more reliable the message is.
score_rank scoreModesMessageX(const unsigned char *uncorrected)
{
    // This is a "valid" DF0 message, but it's not useful; we discard these messages
    static const unsigned char all_zeros[MODES_SHORT_MSG_BYTES] = { 0, 0, 0, 0, 0, 0, 0 };
    if (!memcmp(all_zeros, uncorrected, sizeof(all_zeros)))
        return SR_ALL_ZEROS;

    // try to produce a corrected DF11/17/18, including correcting the DF bits
    unsigned char corrected[14];
    uint32_t short_syndrome, long_syndrome;
    int corrections = correctMessage(uncorrected, corrected, &short_syndrome, &long_syndrome);

    unsigned df = getbits(corrected, 1, 5); // Downlink Format
    switch (df) {
    case 0:  // short air-air surveillance
    case 4:  // surveillance, altitude reply
    case 5:  // surveillance, altitude reply
        {
            if (short_syndrome == UNCHECKED_SYNDROME)
                short_syndrome = modesChecksum((uint8_t *) corrected, MODES_SHORT_MSG_BITS);
            bool recent = icaoFilterTest(short_syndrome);
            return recent ? SR_UNRELIABLE_KNOWN : SR_UNRELIABLE_UNKNOWN;
        }

    case 16: // long air-air surveillance
    case 20: // Comm-B, altitude reply
    case 21: // Comm-B, identity reply
        {
            if (long_syndrome == UNCHECKED_SYNDROME)
                long_syndrome = modesChecksum((uint8_t *) corrected, MODES_LONG_MSG_BITS);
            bool recent = icaoFilterTest(long_syndrome);
            return recent ? SR_UNRELIABLE_KNOWN : SR_UNRELIABLE_UNKNOWN;
        }

    case 24: // Comm-D (ELM)
    case 25: // Comm-D (ELM)
    case 26: // Comm-D (ELM)
    case 27: // Comm-D (ELM)
    case 28: // Comm-D (ELM)
    case 29: // Comm-D (ELM)
    case 30: // Comm-D (ELM)
    case 31: // Comm-D (ELM)
        {
#ifndef ENABLE_DF24
            return SR_UNCORRECTABLE;
#endif
            if (long_syndrome == UNCHECKED_SYNDROME)
                long_syndrome = modesChecksum((uint8_t *) corrected, MODES_LONG_MSG_BITS);
            bool recent = icaoFilterTest(long_syndrome);
            return recent ? SR_UNRELIABLE_KNOWN : SR_UNRELIABLE_UNKNOWN;
        }

    case 11:
        {
            // DF11 All-call reply
            uint32_t addr = getbits(corrected, 9, 32);
            if (short_syndrome == UNCHECKED_SYNDROME)
                short_syndrome = modesChecksum((uint8_t *) corrected, MODES_SHORT_MSG_BITS);
            uint32_t iid = short_syndrome & 0x7F;
            bool recent = icaoFilterTest(addr);

            switch (corrections) {
            case 0:
                if (iid == 0)
                    return recent ? SR_DF11_ACQ_KNOWN : SR_DF11_ACQ_UNKNOWN;
                else
                    return recent ? SR_DF11_IID_KNOWN : SR_DF11_IID_UNKNOWN;
            case 1:
                if (iid == 0)
                    return recent ? SR_DF11_ACQ_1ERROR_KNOWN : SR_DF11_ACQ_1ERROR_UNKNOWN;
                else
                    return recent ? SR_DF11_IID_1ERROR_KNOWN : SR_DF11_IID_1ERROR_UNKNOWN;
            default:
                return SR_UNCORRECTABLE;
            }
        }

    case 17:   // Extended squitter
        {
            uint32_t addr = getbits(corrected, 9, 32);
            bool recent = icaoFilterTest(addr);

            switch (corrections) {
            case 0:
                return recent ? SR_DF17_KNOWN : SR_DF17_UNKNOWN;
            case 1:
                return recent ? SR_DF17_1ERROR_KNOWN : SR_DF17_1ERROR_UNKNOWN;
            case 2:
                return recent ? SR_DF17_2ERROR_KNOWN : SR_DF17_2ERROR_UNKNOWN;
            default:
                return SR_UNCORRECTABLE;
            }
        }

    case 18:   // Extended squitter/non-transponder
        {
            uint32_t addr = getbits(corrected, 9, 32);
            bool recent = icaoFilterTest(addr); // readsb keeps no separate DF18 list

            switch (corrections) {
            case 0:
                return recent ? SR_DF18_KNOWN : SR_DF18_UNKNOWN;
            case 1:
                return recent ? SR_DF18_1ERROR_KNOWN : SR_DF18_1ERROR_UNKNOWN;
            case 2:
                return recent ? SR_DF18_2ERROR_KNOWN : SR_DF18_2ERROR_UNKNOWN;
            default:
                return SR_UNCORRECTABLE;
            }
        }



    default:
        // unknown message type
        return SR_UNKNOWN_DF;
    }
}


// The corrections scoreModesMessageX() assumes, applied: readsb's decoder corrects only
// the DF bits of a DF17, so a DF11 from another DF is handed on already corrected.
// Returns the number of corrected bits, or -1 (out = in)
int correctModesMessageX(const unsigned char *in, unsigned char *out)
{
    uint32_t short_syndrome, long_syndrome;
    return correctMessage(in, out, &short_syndrome, &long_syndrome);
}
