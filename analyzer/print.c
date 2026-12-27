/*

Analyzes NMEA 2000 PGNs.

(C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

This file is part of CANboat.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.

*/

#include <math.h>

#include "analyzer.h"
#include "common.h"
#include "charset-generated-data.h"
#include "utf.h"

extern int       g_variableFieldRepeat[2]; // Actual number of repetitions
bool             g_skip;
int64_t          g_previousFieldValue;
GpsRolloverQuirk g_quirkGpsRollover; // -quirk gps-rollover[=devices]; see correctGpsRollover()
uint64_t         g_isoName[256];     // ISO NAME per source address, learned from PGN 60928 (0 = not seen)
uint8_t          g_msgSrc;           // Source address of the message being printed

static bool unhandledStartOffset(const char *fieldName, size_t startBit)
{
  logError("Field '%s' cannot start on bit %zu\n", fieldName, startBit);
  return false;
}

static bool unhandledBitLength(const char *fieldName, size_t length)
{
  logError("Field '%s' cannot have size %zu\n", fieldName, length);
  return false;
}

// The message output buffer uses the shared growable StringBuffer (common.h)
// rather than a fixed size: a message can be much larger than a single
// fast-packet payload (223 bytes) once ISO Transport Protocol reassembly is
// in play (up to 1785 bytes), and the human-readable/-debug rendering of a
// large repeating field group can need many times that in characters (e.g.
// GNSS Sats in View with a large satellite list). A fixed buffer would
// silently truncate instead of erroring.
static StringBuffer mbuf = {0};

extern void mprintf(const char *format, ...)
{
  va_list ap;

  va_start(ap, format);
  sbAppendFormatV(&mbuf, format, ap);
  va_end(ap);
}

extern void mreset(void)
{
  sbEmpty(&mbuf);
}

extern void mset(size_t location)
{
  sbTruncate(&mbuf, location);
}

extern char mchr(size_t location)
{
  return mbuf.data[location];
}

extern void minsert(size_t location, const char *str)
{
  size_t len = strlen(str);

  sbEnsureCapacity(&mbuf, mbuf.len + len);
  memmove(mbuf.data + location + len, mbuf.data + location, mbuf.len - location);
  memcpy(mbuf.data + location, str, len);
  mbuf.len += len;
  mbuf.data[mbuf.len] = '\0';
}

extern void mwrite(FILE *stream)
{
  fwrite(sbGet(&mbuf), sizeof(char), sbGetLength(&mbuf), stream);
  fflush(stream);
  mreset();
}

extern size_t mlocation(void)
{
  return sbGetLength(&mbuf);
}

extern char *getSep(void)
{
  char *s = sep;

  if (showJson)
  {
    sep = ",";
    if (strchr(s, '{'))
    {
      if (strlen(closingBraces) >= sizeof(closingBraces) - 2)
      {
        logError("Too many braces\n");
        exit(2);
      }
      strcat(closingBraces, "}");
    }
  }
  else
  {
    sep = ";";
  }

  return s;
}

/*
 * Find a field by Order. This will only work for a field that
 * is at a predefined bit offset, so no variable fields before
 * it.
 *
 * It is currently only used for LOOKUP_TYPE_TRIPLET.
 */
static size_t getFieldOffsetByOrder(const Pgn *pgn, size_t order)
{
  size_t i;
  size_t bitOffset = 0;

  for (i = 0; i < order; i++)
  {
    const Field *field = &pgn->fieldList[i];

    if (i + 1 == order)
    {
      return bitOffset;
    }
    bitOffset += field->size;
  }
  return 0;
}

bool adjustDataLenStart(const uint8_t **data, size_t *dataLen, size_t *startBit)
{
  size_t bytes = *startBit >> 3;

  if (bytes < *dataLen)
  {
    *data += bytes;
    *dataLen -= bytes;
    *startBit = *startBit & 7;
    return true;
  }

  return false;
}

/*
 *
 * This is perhaps as good a place as any to explain how CAN messages are layed out by the
 * NMEA. Basically, it's a mess once the bytes are recomposed into bytes (the on-the-wire
 * format is fine).
 *
 * For fields that are aligned on bytes there isn't much of an issue, they appear in our
 * buffers in standard Intel 'least endian' format.
 * For instance the MMSI # 244050447 is, in hex: 0x0E8BEA0F. This will be found in the CAN data as:
 * byte x+0: 0x0F
 * byte x+1: 0xEA
 * byte x+2: 0x8B
 * byte x+3: 0x0e
 *
 * To gather together we loop over the bytes, and keep increasing the magnitude of what we are
 * adding:
 *    for (i = 0, magnitude = 0; i < 4; i++)
 *    {
 *      value += data[i] << magnitude;
 *      magnitude += 8;
 *    }
 *
 * However, when there are two bit fields after each other, lets say A of 2 and then B of 6 bits:
 * then that is layed out MSB first, so the bit mask is 0b11000000 for the first
 * field and 0b00111111 for the second field.
 *
 * This means that if we have a bit field that crosses a byte boundary and does not start on
 * a byte boundary, the bit masks are like this (for a 16 bit field starting at the 3rd bit):
 *
 * 0b00111111 0b11111111 0b11000000
 *     ------   --------   --
 *     000000   11110000   11
 *     543210   32109876   54
 *
 * So we are forced to mask bits 0 and 1 of the first byte. Since we need to process the previous
 * field first, we cannot repeatedly shift bits out of the byte: if we shift left we get the first
 * field first, but in MSB order. We need bit values in LSB order, as the next byte will be more
 * significant. But we can't shift right as that will give us bits in LSB order but then we get the
 * two fields in the wrong order...
 *
 * So for that reason we explicitly test, per byte, how many bits we need and how many we have already
 * used.
 *
 */

bool extractNumber(const Field   *field,
                   const uint8_t *data,
                   size_t         dataLen,
                   size_t         startBit,
                   size_t         bits,
                   int64_t       *value,
                   int64_t       *maxValue)
{
  const bool  hasSign = field ? field->hasSign : false;
  const char *name    = field ? field->name : "<bits>";

  size_t   firstBit;
  size_t   bitsRemaining = bits;
  size_t   magnitude     = 0;
  size_t   bitsInThisByte;
  uint64_t bitMask;
  uint64_t allOnes;
  uint64_t valueInThisByte;
  uint64_t maxv;

  logDebug("extractNumber <%s> startBit=%zu bits=%zu\n", name, startBit, bits);

  // Define the outputs on every path: callers such as fillGlobalsBasedOnField()
  // and showBytesOrBits() read them without checking the return value.
  *value    = 0;
  *maxValue = 0;

  // A key/value record (fieldPrintKeyValue) reads a numeric value type at the
  // width its Length byte announces. Anything wider than a 64-bit word cannot
  // be a number; shifting by `magnitude` past 63 below would be undefined.
  if (bits > 64)
  {
    logDebug("Field '%s' is %zu bits wide, wider than a 64-bit value\n", name, bits);
    return false;
  }

  /* A field whose value another field continues (keel R43): read its own bits, then join the high bits above them.
   * Only for a read of the field's whole width; a truncated read stays its own bits, as before. */
  if (field != NULL && field->continuationBits != 0 && bits == field->size && bits + field->continuationBits <= 64)
  {
    int64_t high;
    int64_t highMax;

    if (!extractNumber(NULL, data, dataLen, startBit, bits, value, maxValue))
    {
      return false;
    }
    if (extractNumber(NULL, data, dataLen, startBit + field->continuationOffset, field->continuationBits, &high, &highMax))
    {
      *value |= (int64_t) ((uint64_t) high << bits);
      *maxValue |= (int64_t) ((uint64_t) highMax << bits);
    }
    return true;
  }

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }

  firstBit = startBit;
  maxv     = 0;

  while (bitsRemaining > 0 && dataLen > 0)
  {
    bitsInThisByte = min(8 - firstBit, bitsRemaining);
    allOnes        = (uint64_t) ((((uint64_t) 1) << bitsInThisByte) - 1);

    // How are bits ordered in bytes for bit fields? There are two ways, first field at LSB or first
    // field as MSB.
    // Experimentation, using the 129026 PGN, has shown that the most likely candidate is LSB.
    bitMask         = allOnes << firstBit;
    valueInThisByte = (*data & bitMask) >> firstBit;

    *value |= valueInThisByte << magnitude;
    maxv |= allOnes << magnitude;

    magnitude += bitsInThisByte;
    bitsRemaining -= bitsInThisByte;
    firstBit += bitsInThisByte;
    if (firstBit >= 8)
    {
      firstBit -= 8;
      data++;
      dataLen--;
    }
  }
  if (bitsRemaining > 0)
  {
    logDebug("Insufficient length in PGN to fill field '%s'\n", name);
    return false;
  }

  if (hasSign)
  {
    if (field && field->offset != 0.0) /* J1939 Excess-K notation; a fraction is in unitOffset */
    {
      *value += (int64_t) field->offset;
      maxv += (int64_t) field->offset;
    }
    else
    {
      maxv >>= 1;
      bool negative = (*value & (((uint64_t) 1) << (bits - 1))) > 0;

      if (negative)
      {
        /* Sign extend value for cases where bits < 64 */
        /* Assume we have bits = 16 and value = -2 then we do: */
        /* 0000.0000.0000.0000.0111.1111.1111.1101 value    */
        /* 0000.0000.0000.0000.0111.1111.1111.1111 maxvalue */
        /* 1111.1111.1111.1111.1000.0000.0000.0000 ~maxvalue */
        *value |= ~maxv;
      }
    }
  }
  else
  {
    if (field && field->offset != 0.0) /* J1939 Excess-K notation; a fraction is in unitOffset */
    {
      *value += (int64_t) field->offset;
      maxv += (int64_t) field->offset;
    }
  }

  *maxValue = (int64_t) maxv;

  logDebug("extractNumber <%s> startBit=%zu bits=%zu value=%" PRId64 " (%" PRIx64 ") max=%" PRId64 "\n",
           name,
           startBit,
           bits,
           *value,
           *value,
           *maxValue);

  return true;
}

/*
 * Is field `order` inside the same repeating set as field `selfOrder`?
 *
 * Both sets are checked. A field is "in" a set when its order falls in
 * [start, start + count). Orders are 1-based; a start of 0 means no set.
 */
static bool inSameRepeatingSet(const Pgn *pgn, size_t selfOrder, size_t order)
{
  uint8_t start[2] = {pgn->repeatingStart1, pgn->repeatingStart2};
  uint8_t count[2] = {pgn->repeatingCount1, pgn->repeatingCount2};

  for (int i = 0; i < 2; i++)
  {
    if (start[i] == 0 || count[i] == 0)
    {
      continue;
    }
    bool selfIn = selfOrder >= start[i] && selfOrder < (size_t) start[i] + count[i];
    bool keyIn  = order >= start[i] && order < (size_t) start[i] + count[i];
    if (selfIn && keyIn)
    {
      return true;
    }
  }
  return false;
}

bool extractNumberByOrder(const Pgn *pgn, size_t order, const uint8_t *data, size_t dataLen, int64_t *value)
{
  const Field *field     = &pgn->fieldList[order - 1];
  size_t       bitOffset = getFieldOffsetByOrder(pgn, order);

  size_t  startBit;
  int64_t maxValue;

  startBit = bitOffset & 7;
  data += bitOffset >> 3;
  dataLen -= bitOffset >> 3;

  return extractNumber(field, data, dataLen, startBit, field->size, value, &maxValue);
}

/*
 * Extract the key field of an INDIRECT_LOOKUP, given where the *value* field
 * actually sits (`selfBit`).
 *
 * getFieldOffsetByOrder() sums field sizes from the start of the message, so
 * it only locates a field's FIRST occurrence. That is right when the key lives
 * outside the value's repeating set - including the forward reference in PGN
 * 60928, where deviceFunction (order 5) is keyed on deviceClass (order 7) -
 * because such a key occurs exactly once.
 *
 * When key and value share a repeating set it is wrong: every record would be
 * resolved against the first record's key. There the distance between the two
 * is fixed, so the key is found relative to where the value actually is.
 */
static bool extractIndirectKey(const Field *field, size_t selfBit, const uint8_t *data, size_t dataLen, int64_t *value)
{
  const Pgn *pgn      = field->pgn;
  size_t     keyOrder = field->lookup.val1Order;

  if (pgn == NULL || keyOrder == 0 || keyOrder > pgn->fieldCount)
  {
    return false;
  }
  if (!inSameRepeatingSet(pgn, field->order, keyOrder))
  {
    return extractNumberByOrder(pgn, keyOrder, data, dataLen, value);
  }

  {
    const Field *keyField  = &pgn->fieldList[keyOrder - 1];
    size_t       staticSelf = getFieldOffsetByOrder(pgn, field->order);
    size_t       staticKey  = getFieldOffsetByOrder(pgn, keyOrder);
    size_t       bitOffset;
    size_t       startBit;
    int64_t      maxValue;

    if (staticKey > staticSelf || selfBit < staticSelf - staticKey)
    {
      return false;
    }
    bitOffset = selfBit - (staticSelf - staticKey);
    startBit  = bitOffset & 7;
    if ((bitOffset >> 3) > dataLen)
    {
      return false;
    }
    data += bitOffset >> 3;
    dataLen -= bitOffset >> 3;
    return extractNumber(keyField, data, dataLen, startBit, keyField->size, value, &maxValue);
  }
}

extern void printEmpty(const char *fieldName, int64_t exceptionValue)
{
  if (showJson)
  {
    if (showJsonEmpty)
    {
      mprintf("null");
    }
    else
    {
      g_skip = true;
    }
  }
  else
  {
    switch (exceptionValue)
    {
      case DATAFIELD_UNKNOWN:
        mprintf("Unknown");
        break;
      case DATAFIELD_OUT_OF_RANGE:
        mprintf("Out Of Range");
        break;
      case DATAFIELD_RESERVED:
        mprintf("Reserved");
        break;
      case DATAFIELD_RESERVED2:
        mprintf("Reserved2");
        break;
      case DATAFIELD_RESERVED3:
        mprintf("Reserved3");
        break;
      default:
        mprintf("Unhandled value %ld", exceptionValue);
    }
  }
}

/* A repeat count as the analyzer keeps it. No fieldset can repeat more than UINT8_MAX times in a
 * message of at most 223 bytes, and analyzer.c multiplies the count by the fieldset's size, so a
 * wider value (a corrupt or misread count) is capped there rather than overflowing an int (#1037). */
static int repeatCount(int64_t value)
{
  if (value < 0)
  {
    return 0;
  }
  return (value > UINT8_MAX) ? UINT8_MAX : (int) value;
}

/*
 * Extract a number field's raw value and its maximum, noting a repeating
 * set's count on the way. Returns false, after printing the field as not
 * available or out of range, when the value is in its top sentinel band or
 * outside its rangeMin and rangeMax; true when it is a reading to print.
 */
static bool extractNumberNotEmpty(const Field   *field,
                                  const char    *fieldName,
                                  const uint8_t *data,
                                  size_t         dataLen,
                                  size_t         startBit,
                                  size_t         bits,
                                  int64_t       *value,
                                  int64_t       *maxValue)
{
  int64_t reserved;

  if (!extractNumber(field, data, dataLen, startBit, bits, value, maxValue))
  {
    return false;
  }

  /* Number of top-of-range sentinel values (Unknown / OutOfRange / Reserved),
   * resolved per field from its bit width or an explicit SPECIAL_VALUES() override. */
  reserved = field->reservedCount;

  if (field->pgn != NULL && field->pgn->repeatingField1 == field->order)
  {
    logDebug("The first repeating fieldset repeats %" PRId64 " times\n", *value);
    g_variableFieldRepeat[0] = repeatCount(*value);
  }

  if (field->pgn != NULL && field->pgn->repeatingField2 == field->order)
  {
    logDebug("The second repeating fieldset repeats %" PRId64 " times\n", *value);
    g_variableFieldRepeat[1] = repeatCount(*value);
  }

  g_previousFieldValue = *value;

  /* If the explicit rangeMax converts exactly to the raw bit-size maximum,
   * every bit pattern is valid (e.g. ISO Address Claim device instance
   * fields); use it as the threshold to disable sentinel stripping. Require
   * an exact match so display caps (radians clamped to 360 deg) don't qualify. */
  int64_t threshold = *maxValue - reserved;
  if (field != NULL && field->rangeMax > 0 && field->resolution > 0.0)
  {
    double range_max_raw = field->rangeMax / field->resolution + 0.5;
    // Guard the int64_t conversion: casting a double >= 2^63 to int64_t is
    // undefined, and such a value can never equal *maxValue (<= INT64_MAX).
    if (range_max_raw < 0x1p63 && (int64_t) range_max_raw == *maxValue)
    {
      threshold = *maxValue;
    }
  }

  // An unsigned 64-bit field's maximum is all ones, which is -1 as an int64_t: compare its bits unsigned, or
  // every value up to 2^63 would be above the threshold.
  if ((*maxValue < 0) ? ((uint64_t) *value > (uint64_t) threshold) : (*value > threshold))
  {
    printEmpty(fieldName, *value - *maxValue);
    return false;
  }

  /* Below the field's rangeMin, a value is out of range (#983): a latitude of
   * -111 deg is not a position. Only a signed field without an offset can get
   * there: an unsigned one starts at its offset, which is its rangeMin. Since a
   * signed field's derived rangeMin is the full negative end of its bits, this
   * only catches a range the database states narrower than the bits. The raw
   * threshold is rounded the way the encoder rounds its range check. */
  if (field != NULL && field->hasSign && field->offset == 0.0 && field->resolution > 0.0 && isfinite(field->rangeMin))
  {
    double range_min_raw = (field->rangeMin - field->unitOffset) / field->resolution;

    if (range_min_raw > -0x1p63 && *value < llround(range_min_raw))
    {
      printEmpty(fieldName, DATAFIELD_OUT_OF_RANGE);
      return false;
    }
  }

  /* Above the field's rangeMax, a value is out of range too (#1167): a latitude
   * of 111 deg is no more a position than one of -111. A derived rangeMax ends
   * just below the field's sentinels, so this only catches a range narrower than
   * the bits. A key/value value has no range of its own: its rangeMax is 0. The
   * threshold is rounded like the one above, with the unit's offset taken off
   * first; *value already holds the whole offset. An unsigned 64-bit value doesn't
   * fit the comparison. */
  if (field != NULL && field->rangeMax > 0.0 && field->resolution > 0.0 && isfinite(field->rangeMax) && *maxValue > 0)
  {
    double range_max_raw = (field->rangeMax - field->unitOffset) / field->resolution;

    if (range_max_raw < 0x1p63 && *value > llround(range_max_raw))
    {
      printEmpty(fieldName, DATAFIELD_OUT_OF_RANGE);
      return false;
    }
  }

  return true;
}

// This is only a different printer than fieldPrintNumber so the JSON can contain a string value
extern bool fieldPrintMMSI(const Field   *field,
                           const char    *fieldName,
                           const uint8_t *data,
                           size_t         dataLen,
                           size_t         startBit,
                           size_t        *bits)
{
  int64_t value;
  int64_t maxValue;

  if (!extractNumberNotEmpty(field, fieldName, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    return true;
  }

  /*
   * No station holds MMSI 0 (its MID, 000, is not assigned), and devices send
   * 0 for "none": a Class B unit without a mothership in 129810, a receiver
   * with garbage. Report it as not available, like the reserved top values.
   */
  if (value == 0)
  {
    printEmpty(fieldName, DATAFIELD_UNKNOWN);
    return true;
  }

  if (showJson)
  {
    mprintf("\"%09u\"", (uint32_t) value);
  }
  else
  {
    mprintf("\"%09u\"", (uint32_t) value);
  }

  return true;
}

/*
 * Print a number field, scaled by its resolution and offset, in its unit.
 * A field that selects the PGN variant prints its description when its
 * value is the matched one.
 * In JSON an integer wider than 53 bits prints as its digits in a string,
 * as a JSON reader can't hold it exactly as a number.
 */
extern bool fieldPrintNumber(const Field   *field,
                             const char    *fieldName,
                             const uint8_t *data,
                             size_t         dataLen,
                             size_t         startBit,
                             size_t        *bits)
{
  int64_t value;
  int64_t maxValue;
  double  a;

  const char *unit       = field->unit;
  double      resolution = field->resolution;

  if (resolution == 0.0)
  {
    resolution = 1.0;
  }

  if (!extractNumberNotEmpty(field, fieldName, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    return true;
  }

  // A field that selects its PGN variant is named by its description, which names the variant, as a
  // lookup names its value: 130822's Command 1 is "Source Report" (#1153).
  if (field->hasMatchValue && field->description != NULL && value == field->matchValue)
  {
    if (showJsonValue)
    {
      mprintf("%" PRId64 ",\"name\":\"%s\"}", value, field->description);
    }
    else if (showJson)
    {
      mprintf("\"%s\"", field->description);
    }
    else
    {
      mprintf("%s", field->description);
    }
    return true;
  }

  logDebug("fieldPrintNumber <%s> value=%" PRIx64 " max=%" PRIx64 " resolution=%g offset=%g unit='%s'\n",
           fieldName,
           value,
           maxValue,
           resolution,
           field->unitOffset,
           (field->unit ? field->unit : "None"));
  if (resolution == 1.0 && field->unitOffset == 0.0)
  {
    logDebug("fieldPrintNumber <%s> print as integer %" PRId64 "\n", fieldName, value);
    if (showJson && *bits > 53)
    {
      // Wider than a double holds exactly, which is how most JSON readers read a number: give its digits.
      if (field->hasSign)
      {
        mprintf("\"%" PRId64 "\"", value);
      }
      else
      {
        mprintf("\"%" PRIu64 "\"", (uint64_t) value);
      }
    }
    else
    {
      mprintf("%" PRId64, value);
    }
    if (!showJson && unit != NULL)
    {
      mprintf(" %s", unit);
    }
  }
  else
  {
    int precision;

    a = (double) value * field->resolution + field->unitOffset;

    // Worked out once per field when the field table is set up (decimalsForResolution).
    precision = field->precision;

    if (showJson)
    {
      mprintf("%.*f", precision, a);
    }
    else if (unit != NULL && strcmp(unit, "m") == 0 && a >= 1000.0)
    {
      mprintf("%.*f km", precision + 3, a / 1000);
    }
    else
    {
      mprintf("%.*f", precision, a);
      if (unit != NULL)
      {
        mprintf(" %s", unit);
      }
    }
  }

  return true;
}

extern bool fieldPrintFloat(const Field   *field,
                            const char    *fieldName,
                            const uint8_t *data,
                            size_t         dataLen,
                            size_t         startBit,
                            size_t        *bits)
{
  union
  {
    float    a;
    uint32_t w;
    uint8_t  b[4];
  } f;

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }

  if (*bits != BYTES(sizeof(f)) || startBit != 0)
  {
    logError("field '%s' FLOAT value unhandled bits=%zu startBit=%zu\n", fieldName, *bits, startBit);
    return false;
  }
  if (dataLen < sizeof(f))
  {
    return false;
  }
#ifdef __BIG_ENDIAN__
  f.b[3] = data[0];
  f.b[2] = data[1];
  f.b[1] = data[2];
  f.b[0] = data[3];
#else
  memcpy(&f.w, data, sizeof(f));
#endif

  // NMEA 2000 sends a FLOAT that is not available as NaN.
  if (isnan(f.a))
  {
    printEmpty(fieldName, DATAFIELD_UNKNOWN);
    return true;
  }

  // The wire value is in the database's unit; fixupUnit may have scaled the
  // resolution and set an offset to present it in another one.
  double a = f.a;
  if (field->resolution != 0.0)
  {
    a = a * field->resolution + field->unitOffset;
  }

  mprintf("%g", a);
  if (!showJson && field->unit != NULL)
  {
    mprintf(" %s", field->unit);
  }

  return true;
}
extern bool fieldPrintDecimal(const Field   *field,
                              const char    *fieldName,
                              const uint8_t *data,
                              size_t         dataLen,
                              size_t         startBit,
                              size_t        *bits)
{
  uint8_t  value = 0;
  uint8_t  bitMask;
  uint64_t bitMagnitude = 1;
  size_t   bit;
  char     buf[128];
  char     digits[2 * sizeof(buf) + 1];
  size_t   n = 0;
  bool     valid = true;

  /* The whole PGN, for the field trailingZeroIsDigit names. */
  const uint8_t *pgnData    = data;
  size_t         pgnDataLen = dataLen;

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }

  bitMask = 1 << startBit;

  /*
   * A field the packet ends inside is not available: the digits that are
   * present are not the number (#962).
   */
  {
    size_t want = (field->size != 0) ? field->size : field->ft->size;

    if (*bits < want || startBit + *bits > dataLen * 8)
    {
      *bits = min(*bits, dataLen * 8 - startBit);
      printEmpty(fieldName, DATAFIELD_UNKNOWN);
      return true;
    }
  }

  /*
   * All bits set is "not available", as it is for every other field type.
   * Without this the loop below prints nothing at all -- each 0xff byte is
   * 255, which fails its own `value < 100` test -- and printField's
   * "print routine did not print anything" guard then throws the whole PGN
   * away. A DSC call whose MMSI of Ship In Distress is simply absent took
   * every other field of the record with it.
   */
  {
    size_t byteCount = (*bits + 7) / 8;
    size_t i;
    bool   allOnes = (byteCount > 0);

    for (i = 0; i < byteCount && allOnes; i++)
    {
      if (data[i] != 0xff)
      {
        allOnes = false;
      }
    }
    if (allOnes)
    {
      printEmpty(fieldName, DATAFIELD_UNKNOWN);
      return true;
    }
  }

  for (bit = 0; bit < *bits && bit < sizeof(buf) * 8; bit++)
  {
    /* Act on the current bit */
    bool bitIsSet = (*data & bitMask) > 0;
    if (bitIsSet)
    {
      value |= bitMagnitude;
    }

    /* Find the next bit */
    if (bitMask == 128)
    {
      bitMask = 1;
      data++;
    }
    else
    {
      bitMask = bitMask << 1;
    }
    bitMagnitude = bitMagnitude << 1;

    if (bit % 8 == 7)
    {
      if (value < 100)
      {
        digits[n++] = (char) ('0' + value / 10);
        digits[n++] = (char) ('0' + value % 10);
      }
      else
      {
        valid = false;
      }
      value        = 0;
      bitMagnitude = 1;
    }
  }
  digits[n] = '\0';

  /*
   * A byte that is not a digit pair (0..99) makes the whole number unknown:
   * dropping just that byte would print a different, valid-looking number
   * (#962). As in the Rust decoder.
   */
  if (!valid || n == 0)
  {
    printEmpty(fieldName, DATAFIELD_UNKNOWN);
    return true;
  }

  /*
   * A value with an odd number of digits is sent with a 0 added at the end:
   * a DSC call sends a 9-digit MMSI as ten digits (ITU-R M.585). Drop it,
   * so the MMSI reads as it does in an MMSI field -- unless the field named
   * by trailingZeroIsDigit says this value's last digit is real, as the ten
   * digits of a geographical area are.
   */
  if (digits[n - 1] == '0')
  {
    int64_t key;
    bool    keep = field->trailingZeroIsDigitOrder != 0
                && extractNumberByOrder(field->pgn, field->trailingZeroIsDigitOrder, pgnData, pgnDataLen, &key)
                && key == field->trailingZeroIsDigitValue;

    if (!keep)
    {
      digits[--n] = '\0';
    }
  }

  /*
   * The digit pairs are text, not a number: a DSC address such as 060173
   * keeps its leading zero, and printed bare it is not valid JSON at all.
   * Quote it in JSON, as an MMSI is.
   */
  if (showJson)
  {
    mprintf("\"%s\"", digits);
  }
  else
  {
    mprintf("%s", digits);
  }
  return true;
}

/*
 * Print a LOOKUP, INDIRECT_LOOKUP or FIELDTYPE_LOOKUP field: the name its
 * lookup (or, for a matched field, its description) gives the value; an
 * unnamed value as its number; and only the field's own top-of-range
 * sentinels as not available. Returns false when a match value differs.
 */
extern bool fieldPrintLookup(const Field   *field,
                             const char    *fieldName,
                             const uint8_t *data,
                             size_t         dataLen,
                             size_t         startBit,
                             size_t        *bits)
{
  char        lookfor[20];
  const char *s = NULL;

  int64_t value;
  int64_t maxValue;

  // Can't use extractNumberNotEmpty when the lookup key might use the 'error/unknown' values.
  if (!extractNumber(field, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    return true;
  }

  if (field->hasMatchValue)
  {
    if (value != field->matchValue)
    {
      logDebug("Field %s value %" PRId64 " does not match %" PRId64 "\n", fieldName, value, field->matchValue);
      g_skip = true;
      return false;
    }
    // A matched lookup is named by its lookup, as everywhere else; the
    // field's description is only the fallback (#1083).
    if (field->lookup.type == LOOKUP_TYPE_NONE)
    {
      s = field->description;
      if (s == NULL)
      {
        sprintf(lookfor, "%" PRId64, value);
        s = lookfor;
      }
    }
  }

  if (s == NULL && field->lookup.type != LOOKUP_TYPE_NONE && value >= 0)
  {
    if (field->lookup.type == LOOKUP_TYPE_PAIR || field->lookup.type == LOOKUP_TYPE_FIELDTYPE)
    {
      /* The FIELDTYPE lookup functions (generated by LOOKUP_FIELDTYPE
       * in lookup.c) set `g_ftf` to a static Field describing the
       * resolved key's value type. They only update g_ftf when a
       * case matches — unknown keys leave g_ftf at whatever the
       * previous lookup put there, so a later DYNAMIC_FIELD_VALUE
       * would decode an unrelated record's Value with a stale field
       * type. Reset g_ftf before the call so a miss is observable
       * downstream (fieldPrintKeyValue's `g_ftf == NULL` branch).
       *
       * Plain PAIR lookups don't touch g_ftf, so the reset is
       * harmless for them. */
      if (field->lookup.type == LOOKUP_TYPE_FIELDTYPE)
      {
        g_ftf = NULL;
      }
      s = (*field->lookup.function.pair)((size_t) value);
    }
    else if (field->lookup.type == LOOKUP_TYPE_TRIPLET)
    {
      int64_t val1;

      logDebug("Triplet extraction for field '%s'\n", field->name);

      if (extractIndirectKey(field, startBit, data, dataLen, &val1))
      {
        s = (*field->lookup.function.triplet)((size_t) val1, (size_t) value);
      }
    }
    // BIT is handled in fieldPrintBitLookup
  }
  if (s == NULL && field->hasMatchValue)
  {
    s = field->description;
  }

  if (s != NULL)
  {
    if (showJsonValue)
    {
      mprintf("%" PRId64 ",\"name\":\"%s\"}", value, s);
    }
    else if (showJson)
    {
      mprintf("\"%s\"", s);
    }
    else
    {
      mprintf("%s", s);
    }
  }
  else
  {
    // Only the field's own top-of-range sentinels are not available; any
    // other value the lookup doesn't name is a value (a 2-bit "error" of 2).
    // At 64 bits maxValue is -1 as an int64_t, so compare unsigned there.
    if (*bits > 1
        && ((maxValue < 0) ? ((uint64_t) value > (uint64_t) maxValue - field->reservedCount)
                           : (value > maxValue - field->reservedCount)))
    {
      printEmpty(fieldName, value - maxValue);
    }
    else if (showJsonValue)
    {
      mprintf("%" PRId64, value);
      if (showJsonEmpty)
      {
        mprintf(",\"name\":null");
      }
      mprintf("}");
    }
    else if (showJson)
    {
      mprintf("%" PRId64, value);
    }
    else
    {
      mprintf("%" PRId64, value);
    }
  }

  return true;
}

/*
 * Print a 64-bit ISO NAME: in JSON as its digits in a string (with -nv also
 * decoded into its 60928 fields), in text as hex followed by those fields.
 * Its top two values print as not available.
 */
extern bool fieldPrintName(const Field   *field,
                           const char    *fieldName,
                           const uint8_t *data,
                           size_t         dataLen,
                           size_t         startBit,
                           size_t        *bits)
{
  const Pgn *pgn            = NULL;
  size_t     variableFields = 0;

  uint64_t value;
  uint64_t maxValue;

  if (!extractNumber(field, data, dataLen, startBit, *bits, (int64_t *) &value, (int64_t *) &maxValue))
  {
    return true;
  }

  logDebug("printFieldName %zu @ %p = %" PRIx64 "\n", dataLen, data, value);

  pgn = searchForPgn(60928);

  logDebug("printFieldName v=%" PRIu64 " max=%" PRIu64 " high=%d\n", value, maxValue, (bool) (value > maxValue - 2));

  if (value > maxValue - 2)
  {
    printEmpty(fieldName, value - maxValue);
  }
  else
  {
    if (showJson)
    {
      // A NAME is 64 bits, more than a JSON number holds exactly in most readers: give its digits.
      mprintf("\"%" PRIu64 "\"", value);

      if (pgn != NULL && showJsonValue)
      {
        mprintf(",\"name\":{");
        sep = "";
        printFields(pgn, data + ((startBit) >> 3), BYTES(8), showData, showJson, &variableFields);
        mprintf("}}");
      }
    }
    else
    {
      mprintf("0x%" PRIx64, value);

      if (pgn != NULL)
      {
        mprintf(" name = [");
        sep = "";
        printFields(pgn, data + ((startBit) >> 3), BYTES(8), showData, showJson, &variableFields);
        mprintf("]");
      }
    }
  }

  return true;
}

extern bool fieldPrintPGN(const Field   *field,
                          const char    *fieldName,
                          const uint8_t *data,
                          size_t         dataLen,
                          size_t         startBit,
                          size_t        *bits)
{
  const char *s   = NULL;
  const Pgn  *pgn = NULL;

  int64_t value;
  int64_t maxValue;

  if (!extractNumberNotEmpty(field, fieldName, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    return true;
  }

  if (!IS_MANUFACTURER_PGN(value))
  {
    pgn = searchForPgn(value);
    if (pgn != NULL)
    {
      s = pgn->description;
    }
  }

  if (value >= maxValue - 2)
  {
    printEmpty(fieldName, value - maxValue);
  }
  else if (s != NULL)
  {
    if (showJsonValue)
    {
      mprintf("%" PRId64 ",\"name\":\"%s\"}", value, s);
    }
    else if (showJson)
    {
      mprintf("%" PRId64, value);
    }
    else
    {
      mprintf("%" PRId64 " (%s)", value, s);
    }
  }
  else
  {
    if (showJsonValue)
    {
      mprintf("%" PRId64, value);
      if (showJsonEmpty)
      {
        mprintf(",\"name\":null");
      }
      mprintf("}");
    }
    else
    {
      mprintf("%" PRId64, value);
    }
  }

  return true;
}

/*
 * Only print reserved fields if they are NOT all ones, in that case we have an incorrect
 * PGN definition.
 */
/*
 * For a reserved or spare field wider than the 64 bits extractNumber reads
 * (130816 has a 144-bit one): whether all its bits are set (ones) or all
 * clear (!ones). False when the field runs past the end of the data.
 */
static bool fieldBitsAllAre(const uint8_t *data, size_t dataLen, size_t startBit, size_t bits, bool ones, bool *same)
{
  size_t i;

  if (startBit + bits > dataLen * 8)
  {
    return false;
  }
  *same = true;
  for (i = startBit; i < startBit + bits; i++)
  {
    if (((data[i >> 3] >> (i & 7)) & 1) != (ones ? 1 : 0))
    {
      *same = false;
      break;
    }
  }
  return true;
}

/*
 * Whether `field` is a RESERVED or SPARE field that only RESERVED or SPARE
 * fields follow in its PGN, in a PGN without repeating sets. Under -empty,
 * such a field is printed even when it holds its default value, so that a
 * record shows how far the message went.
 */
static bool fieldIsTrailingPadding(const Field *field)
{
  const Pgn *pgn = field->pgn;
  size_t     i;

  if (pgn == NULL || pgn->repeatingCount1 > 0 || field < pgn->fieldList || field >= pgn->fieldList + pgn->fieldCount)
  {
    return false;
  }
  for (i = (size_t) (field - pgn->fieldList) + 1; i < pgn->fieldCount; i++)
  {
    const Field *f = &pgn->fieldList[i];

    if (f->ft == NULL || (f->ft->pf != fieldPrintReserved && f->ft->pf != fieldPrintSpare))
    {
      return false;
    }
  }
  return true;
}

/*
 * Only print reserved fields if they are NOT all ones, in that case the device
 * sends something there; under -empty, also a trailing one that is all ones.
 */
extern bool fieldPrintReserved(const Field   *field,
                               const char    *fieldName,
                               const uint8_t *data,
                               size_t         dataLen,
                               size_t         startBit,
                               size_t        *bits)
{
  int64_t value;
  int64_t maxValue;
  bool    same;

  if (*bits > 64)
  {
    if (!fieldBitsAllAre(data, dataLen, startBit, *bits, true, &same) || (same && !(showJson && showJsonEmpty && fieldIsTrailingPadding(field))))
    {
      g_skip = true;
      return true;
    }
    return fieldPrintBinary(field, fieldName, data, dataLen, startBit, bits);
  }
  if (!extractNumber(field, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    // A trailing reserved field that runs off the end of a slightly short
    // message carries no information, so skip it instead of failing the PGN.
    g_skip = true;
    return true;
  }
  if (value == maxValue && !(showJson && showJsonEmpty && fieldIsTrailingPadding(field)))
  {
    g_skip = true;
    return true;
  }

  return fieldPrintBinary(field, fieldName, data, dataLen, startBit, bits);
}

/*
 * Only print spare fields if they are NOT all zeroes, in that case we have an incorrect
 * PGN definition; under -empty, also a trailing one that is all zeroes.
 */
extern bool fieldPrintSpare(const Field   *field,
                            const char    *fieldName,
                            const uint8_t *data,
                            size_t         dataLen,
                            size_t         startBit,
                            size_t        *bits)
{
  int64_t value;
  int64_t maxValue;
  bool    same;

  if (*bits > 64)
  {
    if (!fieldBitsAllAre(data, dataLen, startBit, *bits, false, &same) || (same && !(showJson && showJsonEmpty && fieldIsTrailingPadding(field))))
    {
      g_skip = true;
      return true;
    }
    return fieldPrintBinary(field, fieldName, data, dataLen, startBit, bits);
  }
  if (!extractNumber(field, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    // A trailing spare field that runs off the end of a slightly short
    // message carries no information, so skip it instead of failing the PGN.
    g_skip = true;
    return true;
  }
  if (value == 0 && !(showJson && showJsonEmpty && fieldIsTrailingPadding(field)))
  {
    g_skip = true;
    return true;
  }

  return fieldPrintBinary(field, fieldName, data, dataLen, startBit, bits);
}

extern bool fieldPrintBitLookup(const Field   *field,
                                const char    *fieldName,
                                const uint8_t *data,
                                size_t         dataLen,
                                size_t         startBit,
                                size_t        *bits)
{
  int64_t  value;
  int64_t  maxValue;
  uint64_t bitValue;
  size_t   bit;
  char    *sep;

  if (!extractNumber(field, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    return true;
  }
  if (value == 0)
  {
    if (showJson)
    {
      // No bits set: an empty list, so it reads back as 0. Leaving the field
      // out would make it unknown, which encodes as every bit set.
      mprintf("[]");
    }
    else
    {
      mprintf("None");
    }
    return true;
  }

  logDebug("RES_BITFIELD length %zu value %" PRIx64 "\n", *bits, value);

  if (showJsonValue)
  {
    sep = "[";
  }
  else if (showJson)
  {
    sep = "[";
  }
  else
  {
    sep = "";
  }

  for (bitValue = 1, bit = 0; bit < *bits; (bitValue <<= 1), bit++)
  {
    bool isSet = (value & bitValue) != 0;
    logDebug("RES_BITFIELD is bit %zu value %" PRIx64 " set? = %d\n", bit, bitValue, isSet);
    if (isSet)
    {
      const char *s = (*field->lookup.function.pair)(bit);

      if (s != NULL)
      {
        if (showJsonValue)
        {
          mprintf("%s{\"value\":%" PRIu64 ",\"name\":\"%s\"}", sep, bitValue, s);
        }
        else if (showJson)
        {
          mprintf("%s\"%s\"", sep, s);
        }
        else
        {
          mprintf("%s%s", sep, s);
        }
      }
      else
      {
        if (showJsonValue)
        {
          mprintf("%s{\"value\":%" PRIu64 ",\"name\":null}", sep, bitValue);
        }
        else
        {
          mprintf("%s%" PRIu64, sep, bitValue);
        }
      }
      sep = ",";
    }
  }
  if (showJson)
  {
    if (*sep != '[')
    {
      mprintf("]");
    }
    else
    {
      mprintf("[]");
    }
  }
  return true;
}

extern bool fieldPrintLatLon(const Field   *field,
                             const char    *fieldName,
                             const uint8_t *data,
                             size_t         dataLen,
                             size_t         startBit,
                             size_t        *bits)
{
  uint64_t absVal;
  int64_t  value;
  int64_t  maxValue;
  bool     isLongitude = (strstr(fieldName, "ongit") != NULL);
  double   dd;
  double   degrees;
  double   remainder;
  double   minutes;
  double   seconds;

  logDebug("fieldPrintLatLon for '%s' startbit=%zu bits=%zu\n", fieldName, startBit, *bits);

  if (!extractNumberNotEmpty(field, fieldName, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    return true;
  }

  absVal = (value < 0) ? -value : value;
  dd     = (double) value * field->resolution;

  if (showGeo == GEO_DD)
  {
    mprintf("%10.7f", dd);
  }
  else
  {
    if (showJsonValue)
    {
      mprintf("%" PRId64 ",\"name\":", value);
    }
    if (showGeo == GEO_DM)
    {
      dd        = (double) absVal * field->resolution;
      degrees   = floor(dd);
      remainder = dd - degrees;
      minutes   = remainder * 60.;

      // Print the degrees as a double: a key/value record can read a wide value as a
      // latitude, and its degrees may not fit any integer type (#1037).
      mprintf((showJson ? "\"%02.0f&deg; %6.3f %c\"" : "%02.0fd %6.3f %c"),
              degrees,
              minutes,
              (isLongitude ? ((value >= 0) ? 'E' : 'W') : ((value >= 0) ? 'N' : 'S')));
    }
    else
    {
      dd        = (double) absVal * field->resolution;
      degrees   = floor(dd);
      remainder = dd - degrees;
      minutes   = floor(remainder * 60.);
      seconds   = (remainder * 3600.) - 60. * minutes;

      if (seconds >= 59.9995)
      {
        minutes += 1.0;
        seconds = 0.0;
      }
      if (minutes >= 60.0)
      {
        degrees += 1.0;
        minutes = 0.0;
        seconds = 0.0;
      }

      mprintf((showJson ? "\"%02.0f&deg;%02.0f&rsquo;%06.3f&rdquo;%c\"" : "%02.0fd %02.0f' %06.3f\"%c"),
              degrees,
              minutes,
              seconds,
              (isLongitude ? ((value >= 0) ? 'E' : 'W') : ((value >= 0) ? 'N' : 'S')));
    }
    if (showJsonValue)
    {
      mprintf("}");
    }
  }
  return true;
}

extern bool fieldPrintTime(const Field   *field,
                           const char    *fieldName,
                           const uint8_t *data,
                           size_t         dataLen,
                           size_t         startBit,
                           size_t        *bits)
{
  uint64_t unitspersecond;
  uint32_t hours;
  uint32_t minutes;
  uint32_t seconds;
  uint32_t fraction;
  int64_t  value;
  int64_t  maxValue;
  uint64_t t;
  int      digits;

  const char *sign = "";

  if (!extractNumberNotEmpty(field, fieldName, data, dataLen, startBit, *bits, &value, &maxValue))
  {
    return true;
  }

  logDebug("fieldPrintTime(<%s>, \"%s\") v=%" PRId64 " res=%g max=0x%" PRIx64 "\n",
           field->name,
           fieldName,
           value,
           field->resolution,
           maxValue);

  if (value < 0)
  {
    value = -value;
    sign  = "-";
  }

  if (field->resolution < 1.0)
  {
    unitspersecond = (uint64_t) (1.0 / field->resolution);
  }
  else
  {
    unitspersecond = 1;
    value *= (int64_t) field->resolution;
  }

  t        = (uint64_t) value;
  seconds  = t / unitspersecond;
  fraction = t % unitspersecond;
  minutes  = seconds / 60;
  seconds  = seconds % 60;
  hours    = minutes / 60;
  minutes  = minutes % 60;

  /*
   * How many decimals to show, and `fraction` expressed in them.
   *
   * `fraction` counts resolution units, not decimal places. Printing it as a
   * decimal is only correct when there are a power of ten of those per second.
   * DURATION_UFIX8_5MS has 200/s, so 19 units -- 0.095 s -- came out as
   * "00:00:00.19", and 150 units (0.750 s) as "00:00:00.150", three digits in
   * a two-digit field. Take the width from the units-per-second instead (the
   * smallest power of ten that covers it) and scale the fraction into it.
   *
   * Done in integer arithmetic on purpose: deriving the width by multiplying
   * the resolution by ten until it reaches 1.0 would be at the mercy of
   * binary rounding, and 0.0001 -- 23 fields -- is exactly the sort of value
   * that lands a hair under and gains a digit.
   */
  {
    uint64_t scale = 1;

    digits = 0;
    while (scale < unitspersecond && digits < 9)
    {
      scale *= 10;
      digits++;
    }
    if (digits > 0 && unitspersecond > 0)
    {
      fraction = (uint32_t) (((uint64_t) fraction * scale) / unitspersecond);
    }
  }

  if (showJson)
  {
    /*
     * JSON gives a time of day or a duration as a number of seconds, like every other quantity in
     * it, in SI and Metric alike; -nv keeps the clock form as the name.
     */
    uint64_t whole = t / unitspersecond;

    if (digits > 0)
    {
      mprintf("%s%" PRIu64 ".%0*u", sign, whole, digits, fraction);
    }
    else
    {
      mprintf("%s%" PRIu64, sign, whole);
    }
    if (showJsonValue)
    {
      if (digits > 0)
      {
        mprintf(",\"name\":\"%s%02u:%02u:%02u.%0*u\"}", sign, hours, minutes, seconds, digits, fraction);
      }
      else
      {
        mprintf(",\"name\":\"%s%02u:%02u:%02u\"}", sign, hours, minutes, seconds);
      }
    }
  }
  else
  {
    if (fraction)
    {
      mprintf("%s%02u:%02u:%02u.%0*u", sign, hours, minutes, seconds, digits, fraction);
    }
    else
    {
      mprintf("%s%02u:%02u:%02u", sign, hours, minutes, seconds);
    }
  }
  return true;
}

/*
 * One GPS rollover epoch: the week number is 10 bits counted from
 * 1980-01-06, so it wraps every 1024 weeks = 7168 days (1999-08-22,
 * 2019-04-07, next 2038-11-21). A receiver resolves the wrap with a
 * base week from its firmware build date; one that was never updated
 * keeps a base that is one -- or, if it also missed 1999, two -- epochs
 * stale and reports dates that far in the past. Only the week number
 * wraps, so the time of day is right and the fix is a whole number of
 * epochs.
 */
#define GPS_ROLLOVER_DAYS (7168u)
/* Largest day count that is a date rather than a sentinel: 2149-06-03. */
#define MAX_DATE_DAY (0xfffcu)
/*
 * Floor for "today": a boat computer without an RTC comes up believing
 * it is 1970 and gets its clock *from* the GPS we are correcting, so
 * the system clock alone is not a usable reference. 2026-01-01.
 */
#define MIN_REFERENCE_DAY (20454u)

/*
 * Parse the device list of -quirk gps-rollover=<device>[,<device>...]:
 * a source address (4), manufacturer code and unique number
 * (1851:491603), an ISO NAME in hex (0x...), or the single word 'all'.
 */
/* Strip leading and trailing whitespace in place; returns the new start. */
static char *trimWhitespace(char *s)
{
  size_t len;

  while (isspace((unsigned char) *s))
  {
    s++;
  }
  len = strlen(s);
  while (len > 0 && isspace((unsigned char) s[len - 1]))
  {
    s[--len] = '\0';
  }
  return s;
}

bool parseGpsRolloverDevices(const char *list)
{
  char *copy = strdup(list);
  char *save = NULL;
  char *item;
  char *trimmed;
  bool  ok = true;

  if (copy == NULL)
  {
    return false;
  }
  trimmed = trimWhitespace(copy);
  if (strcasecmp(trimmed, "all") == 0)
  {
    g_quirkGpsRollover.all = true;
    free(copy);
    return true;
  }
  if (*trimmed == '\0')
  {
    logError("-quirk gps-rollover= needs a device list, or 'all'\n");
    free(copy);
    return false;
  }
  // strtok_r() would silently skip an empty item; reject it like the Rust side does.
  if (*trimmed == ',' || trimmed[strlen(trimmed) - 1] == ',' || strstr(trimmed, ",,") != NULL)
  {
    logError("-quirk gps-rollover: empty device in '%s'\n", list);
    free(copy);
    return false;
  }

  for (item = strtok_r(trimmed, ",", &save); item != NULL && ok; item = strtok_r(NULL, ",", &save))
  {
    char              *end;
    unsigned long long value;

    item = trimWhitespace(item);
    if (strcasecmp(item, "all") == 0)
    {
      logError("-quirk gps-rollover: 'all' cannot be combined with a device list\n");
      ok = false;
    }
    else if (strncasecmp(item, "0x", 2) == 0)
    {
      // Hex digits only: strtoull() would also take a sign or embedded
      // whitespace, and 16 digits is exactly a 64-bit NAME, so no overflow.
      size_t digits = strspn(item + 2, "0123456789abcdefABCDEF");

      value = strtoull(item + 2, &end, 16);
      // Zero is what g_isoName[] holds for "no claim seen yet", and no
      // real device claims it, so it is not a NAME either.
      if (digits == 0 || digits > 16 || item[2 + digits] != '\0' || value == 0
          || g_quirkGpsRollover.nameCount >= GPS_ROLLOVER_MAX_DEVICES)
      {
        logError("-quirk gps-rollover: '%s' is not a hexadecimal ISO NAME\n", item);
        ok = false;
      }
      else
      {
        g_quirkGpsRollover.name[g_quirkGpsRollover.nameCount++] = value;
      }
    }
    else if (strchr(item, ':') != NULL)
    {
      unsigned long long unique;

      value = strtoull(item, &end, 10);
      if (end == item || *end != ':' || value >= (1u << 11))
      {
        logError("-quirk gps-rollover: '%s' is not <manufacturer code>:<unique number>\n", item);
        ok = false;
      }
      else
      {
        char *ustart = end + 1;

        unique = strtoull(ustart, &end, 10);
        if (end == ustart || *end != '\0' || unique >= (1u << 21) || g_quirkGpsRollover.productCount >= GPS_ROLLOVER_MAX_DEVICES)
        {
          logError("-quirk gps-rollover: '%s' is not <manufacturer code>:<unique number>\n", item);
          ok = false;
        }
        else
        {
          g_quirkGpsRollover.product[g_quirkGpsRollover.productCount++] = (uint32_t) ((value << 21) | unique);
        }
      }
    }
    else
    {
      value = strtoull(item, &end, 10);
      if (end == item || *end != '\0')
      {
        logError("-quirk gps-rollover: '%s' is not a device: use a source address, "
                 "<manufacturer code>:<unique number>, 0x<hex NAME>, or all\n",
                 item);
        ok = false;
      }
      else if (value > 251)
      {
        logError("-quirk gps-rollover: '%s' is not a source address (0-251); to name a device by its NAME "
                 "use <manufacturer code>:<unique number> or 0x<hex NAME>\n",
                 item);
        ok = false;
      }
      else
      {
        g_quirkGpsRollover.address[value] = true;
      }
    }
  }
  free(copy);
  return ok;
}

/*
 * Is the device sending from `src` one the user listed? By address
 * directly; by NAME or manufacturer:unique only once its PGN 60928
 * Address Claim has gone by, so the entry follows the device if it
 * moves to another address and stops matching whoever takes the old one.
 */
static bool gpsRolloverDeviceListed(uint8_t src)
{
  uint64_t name;
  size_t   i;

  if (g_quirkGpsRollover.all || g_quirkGpsRollover.address[src])
  {
    return true;
  }
  name = g_isoName[src];
  if (name == 0)
  {
    return false;
  }
  for (i = 0; i < g_quirkGpsRollover.nameCount; i++)
  {
    if (g_quirkGpsRollover.name[i] == name)
    {
      return true;
    }
  }
  for (i = 0; i < g_quirkGpsRollover.productCount; i++)
  {
    if (g_quirkGpsRollover.product[i] == (uint32_t) name)
    {
      return true;
    }
  }
  return false;
}

/*
 * Snap a rolled-over date to the epoch nearest today -- which is what
 * the receiver's own base-week logic does, so it handles a doubly stale
 * receiver and the 2038 rollover without a code change.
 *
 * Which dates: with no device list, only those a GNSS receiver on our
 * own bus produced -- 129029, 129033, and 126992 when its source is GPS
 * -- because those are the only DATE fields whose origin the PGN itself
 * tells us. A device the user listed (-quirk gps-rollover=...) takes its
 * clock from that receiver, so every date it stamps is wrong too:
 * correct all of them, except the ones it merely relays -- the AIS
 * reports 129793/129794 carry another station's clock, and 127258 Age
 * of Service is the date of the variation model. `msg`/`msgLen` are the
 * whole message, before adjustDataLenStart() moved the caller's pointer
 * to the field.
 */
static uint16_t correctGpsRollover(const Field *field, const uint8_t *msg, size_t msgLen, uint16_t d)
{
  int64_t  source;
  uint64_t today;
  uint32_t reference;
  uint32_t behind;
  uint32_t epochs;
  uint32_t corrected;

  if (!g_quirkGpsRollover.enabled || field->pgn == NULL)
  {
    return d;
  }

  if (gpsRolloverDeviceListed(g_msgSrc))
  {
    switch (field->pgn->pgn)
    {
      case 129793: // AIS UTC and Date Report: another station's clock
      case 129794: // AIS Class A Static and Voyage Related Data: another station's ETA
      case 127258: // Magnetic Variation: age of the WMM model, not a clock
        return d;

      default:
        break;
    }
  }
  else
  {
    switch (field->pgn->pgn)
    {
      case 129029: // GNSS Position Data
      case 129033: // Time & Date
        break;

      case 126992: // System Time, but only when Source (field 2) is GPS.
        // GLONASS counts weeks from its own epoch; radio station and the
        // local cesium/rubidium/crystal clocks do not roll over at all.
        if (!extractNumberByOrder(field->pgn, 2, msg, msgLen, &source) || source != 0)
        {
          return d;
        }
        break;

      default:
        return d;
    }
  }

  today     = (uint64_t) time(NULL) / 86400;
  reference = (today > UINT16_MAX) ? UINT16_MAX : (uint32_t) today;
  if (reference < MIN_REFERENCE_DAY)
  {
    reference = MIN_REFERENCE_DAY;
  }

  behind = (reference > d) ? reference - d : 0;
  epochs = (behind + GPS_ROLLOVER_DAYS / 2) / GPS_ROLLOVER_DAYS;
  if (epochs == 0)
  {
    return d;
  }
  corrected = d + epochs * GPS_ROLLOVER_DAYS;
  if (corrected > MAX_DATE_DAY)
  {
    return d;
  }
  return (uint16_t) corrected;
}

extern bool fieldPrintDate(const Field   *field,
                           const char    *fieldName,
                           const uint8_t *data,
                           size_t         dataLen,
                           size_t         startBit,
                           size_t        *bits)
{
  char           buf[sizeof("2008.03.10") + 1];
  time_t         t;
  struct tm     *tm;
  uint16_t       d;
  const uint8_t *msg    = data;
  size_t         msgLen = dataLen;

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }

  if (startBit != 0)
  {
    return unhandledStartOffset(fieldName, startBit);
  }
  if (*bits != 16)
  {
    return unhandledBitLength(fieldName, *bits);
  }
  if (dataLen < *bits / 8)
  {
    return true;
  }

  d = data[0] + (data[1] << 8);

  if (d >= 0xfffd)
  {
    printEmpty(fieldName, d - INT64_C(0xffff));
    return true;
  }

  d = correctGpsRollover(field, msg, msgLen, d);

  // Widen before multiplying: d * 86400 overflows a 32-bit int from
  // 2038-01-19 onwards, and the sentinel check above lets d run to
  // 0xfffc = 2149-06-03.
  t  = (time_t) d * 86400;
  tm = gmtime(&t);
  if (!tm)
  {
    logAbort("Unable to convert %u to gmtime\n", (unsigned int) t);
  }
  strftime(buf, sizeof(buf), "%Y.%m.%d", tm);
  if (showJson)
  {
    if (showJsonValue)
    {
      mprintf("%" PRIu16 ",\"name\":\"%s\"}", d, buf);
    }
    else
    {
      mprintf("\"%s\"", buf);
    }
  }
  else
  {
    mprintf("%s", buf);
  }
  return true;
}

/* Emit one Unicode codepoint as UTF-8. The RDS G0 table reaches U+2551, so
 * three-byte forms occur (the arrows, the box-drawing bar, the euro sign). */
static void print_utf8_codepoint(uint32_t cp)
{
  if (cp < 0x80)
  {
    mprintf("%c", (int) cp);
  }
  else if (cp < 0x800)
  {
    mprintf("%c%c", 0xc0 | (cp >> 6), 0x80 | (cp & 0x3f));
  }
  else
  {
    mprintf("%c%c%c", 0xe0 | (cp >> 12), 0x80 | ((cp >> 6) & 0x3f), 0x80 | (cp & 0x3f));
  }
}

static void print_ascii_json_escaped(const uint8_t *data, int len, const char *encoding)
{
  int c;
  int k;

  /* A field may declare the charset its bytes are in when they are not UTF-8;
   * NULL (the usual case) means Latin-1. Fusion forwards FM radio text with its
   * RDS bytes unconverted, and there 0x91 is 'a with diaeresis' where Latin-1
   * has a C1 control character. The UTF-8 test below still wins, so a device
   * that starts sending UTF-8 -- which RDS2 does -- keeps decoding. */
  bool rds_g0 = encoding != NULL && strcmp(encoding, "RDS_G0") == 0;

  /* NMEA 2000 leaves the meaning of a byte >= 0x80 undefined in an 8-bit string
   * field, and devices disagree. On one bus a Fusion sends UTF-8 (c5 ab = U+016B
   * in samples/fusion-126998-utf8.raw) while a B&G sends Latin-1 (e6 = 'ae' in
   * samples/bandg-129285-latin1.raw) -- same field type, same STRING_LAU control
   * byte. So the encoding is a property of neither, and has to come from the
   * bytes: a run that is well-formed UTF-8 is passed through untouched, anything
   * else is read as Latin-1 and re-encoded below. Either way the output is valid
   * UTF-8 and no byte value is lost, where before this we emitted the raw byte
   * and produced JSON that no strict parser would accept. See #864. */
  bool utf8 = utf8_is_valid(data, (size_t) len);

  for (k = 0; k < len; k++)
  {
    c = data[k];
    switch (c)
    {
      case '\b':
        mprintf("%s", "\\b");
        break;

      case '\n':
        mprintf("%s", "\\n");
        break;

      case '\r':
        mprintf("%s", "\\r");
        break;

      case '\t':
        mprintf("%s", "\\t");
        break;

      case '\f':
        mprintf("%s", "\\f");
        break;

      case '"':
        mprintf("%s", "\\\"");
        break;

      case '\\':
        mprintf("%s", "\\\\");
        break;

      case '/':
        mprintf("%s", "\\/");
        break;

      /* There is deliberately no 0xff case here. One used to return early,
       * on the grounds that Simrad VHF systems use 0xff as end-of-field with
       * noise following (00a19d09, 2022). It was written as `case '\377':`,
       * which is a *char* constant: -1 where char is signed, so it only ever
       * matched on ARM Linux and musl and was dead code on x86-64 and macOS.
       * The analyzer therefore decoded strings differently depending on the
       * platform for four years and 51 releases -- see #902 -- and the
       * truncation never once ran on the platforms most people use, which is
       * the evidence that it was not load-bearing.
       *
       * Removing it settles that split toward what the Rust decoders already
       * do, which is to map the byte and keep going. A trailing 0xff run is
       * not affected either way: printString trims it before this function is
       * ever called, so only an interior 0xff reaches here. */

      default:
        if (c < 0x20)
        {
          /* Every other control character has to be escaped or the result is
           * not JSON at all -- a bare 0x03 in a string makes a strict parser
           * reject the whole line. Seen on PGN 262657's Sentence field. The
           * cases above cover the ones with a short form; these take the
           * \u00XX one, which is what canboat's Rust output already emits. */
          mprintf("\\u%04x", c);
        }
        else if (rds_g0 && !utf8)
        {
          /* The field declared Basic RDS and the bytes are not UTF-8, so read
           * the whole run through that table -- including below 0x80, where
           * RDS differs from ASCII at 0x24, 0x5E, 0x60 and 0x7E. A code the
           * standard leaves undefined maps to 0 and keeps its byte value. */
          uint16_t cp = RDS_G0_TO_UNICODE[c - 0x20];

          print_utf8_codepoint(cp != 0 ? cp : (uint32_t) c);
        }
        else if (c < 0x80 || utf8)
        {
          mprintf("%c", c);
        }
        else
        {
          /* A Latin-1 byte: U+0080..U+00FF all encode as two UTF-8 bytes. */
          mprintf("%c%c", 0xc0 | (c >> 6), 0x80 | (c & 0x3f));
        }
    }
  }
}

static bool printString(const char *fieldName, const uint8_t *data, size_t len, const char *encoding)
{
  const uint8_t *p;

  if (len > 0)
  {
    // find the first zero byte (Raymarine does this, followed by junk)
    for (p = data; p < data + len - 1; p++)
    {
      if (*p == '\0')
      {
        logDebug("printString: shorten len from %zu to %zu (C string seen)\n", len, p - data);
        len = p - data;
        p--;
        break;
        // still do the next part, maybe they have @ or spaces at the end still?
      }
    }
    // rtrim funny stuff from end, we see all sorts. 0xff is believed to be the correct
    // content according to NMEA 2000. '@' originates from badly converted NMEA AIS data.
    // Space is just to avoid funny strings, 0 looks like incorrect C data.
    while (len > 0 && (*p == 0xff || isspace((unsigned char) *p) || *p == 0 || *p == '@'))
    {
      len--;
      p--;
    }
  }

  if (len == 0)
  {
    printEmpty(fieldName, DATAFIELD_UNKNOWN);
    return true;
  }

  if (showJson)
  {
    mprintf("\"");
    print_ascii_json_escaped(data, len, encoding);
    mprintf("\"");
  }
  else
  {
    print_ascii_json_escaped(data, len, encoding);
  }

  return true;
}

/**
 * Fixed length string where the length is defined by the field definition.
 */
extern bool fieldPrintStringFix(const Field   *field,
                                const char    *fieldName,
                                const uint8_t *data,
                                size_t         dataLen,
                                size_t         startBit,
                                size_t        *bits)
{
  size_t len = field->size / 8;

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }

  logDebug("fieldPrintStringFix('%s',%zu) size=%zu\n", fieldName, dataLen, len);

  len   = CB_MIN(len, dataLen); // Cap length to remaining bytes in message
  *bits = BYTES(len);
  return printString(fieldName, data, len, field->encoding);
}

extern bool fieldPrintStringLZ(const Field   *field,
                               const char    *fieldName,
                               const uint8_t *data,
                               size_t         dataLen,
                               size_t         startBit,
                               size_t        *bits)
{
  // STRINGLZ format is <len> [ <data> ... ] <zero>
  size_t len;

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }

  // Cap to dataLen
  len   = *data++;
  len   = CB_MIN(len, dataLen - 1);
  *bits = BYTES(len + 2);

  return printString(fieldName, data, len, field->encoding);
}

extern bool fieldPrintStringLAU(const Field   *field,
                                const char    *fieldName,
                                const uint8_t *data,
                                size_t         dataLen,
                                size_t         startBit,
                                size_t        *bits)
{
  // STRINGLAU format is <len> <control> [ <data> ... ]
  // where <control> == 0 = UTF16
  //       <control> == 1 = ASCII(?) or maybe UTF8?
  int     control;
  size_t  len;
  size_t  utf8_len;
  utf8_t *utf8 = NULL;
  bool    r;

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }
  logDebug("fieldPrintStringLAU: <%s> data=%p len=%zu startBit=%zu bits=%zu\n", fieldName, data, dataLen, startBit, *bits);

  len     = *data++;
  control = *data++;
  if (len < 2 || dataLen < 2)
  {
    logError("field '%s': Invalid string length %zu in STRING_LAU field\n", fieldName, len);
    return false;
  }
  len = CB_MIN(len, dataLen) - 2;

  *bits = BYTES(len + 2);

  if (control == 0)
  {
    utf8_len = utf16_to_utf8(data, len / 2, NULL, 0);
    utf8     = malloc(utf8_len + 1);

    if (utf8 == NULL)
    {
      die("Out of memory");
    }
    logDebug("fieldprintStringLAU: UTF16 len %zu requires %zu utf8 bytes\n", len / 2, utf8_len);
    len  = utf16_to_utf8(data, len / 2, utf8, utf8_len + 1);
    data = utf8;
  }
  else if (control > 1 && control != 0xff)
  {
    logError("Unhandled string type %d in PGN\n", control);
    return false;
  }
  // control == 1 is ASCII. control == 0xff marks an unset field: the length byte is
  // present but the encoding byte and the content are 0xff filler (seen on the H5000
  // pilot in PGN 126998, samples/h5000_pilot_126998.raw). printString() trims the
  // trailing 0xff run to an empty string, so let it fall through rather than aborting
  // the whole PGN.

  r = printString(fieldName, data, len, field->encoding);
  if (utf8 != NULL)
  {
    free(utf8);
  }
  return r;
}

extern bool fieldPrintBinary(const Field   *field,
                             const char    *fieldName,
                             const uint8_t *data,
                             size_t         dataLen,
                             size_t         startBit,
                             size_t        *bits)
{
  size_t      i;
  size_t      remaining_bits;
  const char *s;

  if (!adjustDataLenStart(&data, &dataLen, &startBit))
  {
    return false;
  }

  if (*bits == 0 && strcmp(field->fieldType, "BINARY") == 0)
  {
    // The length is in the previous field. This is heuristically defined right now, it might change.
    // The only PGNs where this happens are AIS PGNs 129792, 129795 and 129797.
    *bits = g_previousFieldValue;
  }

  if (startBit + *bits > dataLen * 8)
  {
    *bits = dataLen * 8 - startBit;
  }

  if (showJson)
  {
    mprintf("\"");
  }
  remaining_bits = *bits;
  s              = "";
  // The field's bits are its value, from bit 0, as for a number field: a
  // field that starts mid-byte takes each output byte from two source bytes.
  for (i = 0; remaining_bits != 0; i++)
  {
    unsigned int v = data[i] >> startBit;

    if (i + 1 < dataLen)
    {
      v |= (unsigned int) data[i + 1] << (8 - startBit);
    }
    if (remaining_bits < 8)
    {
      // only the lower remaining_bits should be used
      v &= (1u << remaining_bits) - 1;
      remaining_bits = 0;
    }
    else
    {
      remaining_bits -= 8;
    }
    mprintf("%s%2.02X", s, v & 0xff);
    s = " ";
  }
  if (showJson)
  {
    mprintf("\"");
  }
  return true;
}

const Field *g_ftf         = NULL;
int64_t      g_length      = 0;
bool         g_lengthValid = false;

/*
 * Print a key/value record's value (DYNAMIC_FIELD_VALUE) as the field type
 * its key resolved to (`g_ftf`), over the record's length when one was
 * given, or as binary data when the key is unknown. A value cut off by the
 * end of the message is skipped. Returns the value printer's result.
 */
extern bool fieldPrintKeyValue(const Field   *field,
                               const char    *fieldName,
                               const uint8_t *data,
                               size_t         dataLen,
                               size_t         startBit,
                               size_t        *bits)
{
  bool r = false;

  if (g_lengthValid)
  {
    *bits = ((size_t) g_length) * 8;
  }
  else
  {
    *bits = field->size;
  }
  logDebug("fieldPrintKeyValue('%s') bits=%zu\n", fieldName, *bits);

  // An explicit length of zero means the value is present but empty (e.g. PGN 130823 directory
  // entries that only declare a data type). Skip the field cleanly so it is simply omitted rather
  // than triggering the "print routine did not print anything" guard in text mode.
  if (g_lengthValid && *bits == 0)
  {
    g_skip        = true;
    g_ftf         = NULL;
    g_length      = 0;
    g_lengthValid = false;
    return true;
  }

  if (dataLen >= ((startBit + *bits) >> 3))
  {
    if (g_ftf != NULL)
    {
      Field f = *g_ftf;

      logDebug("fieldPrintKeyValue('%s') is actually a '%s' field bits=%u\n", fieldName, f.ft->name, f.size);

      if (*bits == 0)
      {
        *bits = f.size;
      }
      if (*bits == 0 && f.ft && f.ft->name && strcmp(f.ft->name, "LOOKUP") == 0)
      {
        *bits = f.lookup.size;
      }

      // The field a key resolves to is not one of pgnList's fields, so the pass in fieldtype.c that
      // gives every field its reservedCount never reaches it: give a number, a time or a lookup the
      // top-of-range sentinels of the width it is read at, as any field of that width has. An unset
      // B&G Trip 2 Time (0xffffffff) is then Unknown rather than 1193:02:47.295.
      if (f.ft->pf == fieldPrintNumber || f.ft->pf == fieldPrintTime || f.ft->pf == fieldPrintLookup)
      {
        f.reservedCount = reservedCountForSize((uint32_t) *bits);
      }

      // A string's length is the record's, not its field type's.
      if (f.ft->pf == fieldPrintStringFix)
      {
        f.size = (uint32_t) *bits;
      }

      if ((*bits > 64 && f.ft->pf != fieldPrintBinary && f.ft->pf != fieldPrintStringFix && f.ft->pf != fieldPrintStringLZ
           && f.ft->pf != fieldPrintStringLAU)
          || (*bits != 64 && f.ft->pf == fieldPrintName))
      {
        // The key says the value is a number, the record's length says it is
        // wider than any number can be, or that a NAME is not 64 bits. Skip the value but keep the announced
        // width, so the next record is still read from the right offset.
        logDebug("fieldPrintKeyValue('%s'): %zu bits is wider than a %s value, skipping\n", fieldName, *bits, f.ft->name);
        g_skip = true;
        r      = true;
      }
      else
      {
        r = (f.ft->pf)(&f, fieldName, data, dataLen, startBit, bits);
      }
    }
    else
    {
      // The Key did not resolve to a field type and there is no explicit
      // DYNAMIC_FIELD_LENGTH. The value occupies the rest of the frame, so
      // fall back to that length and still print the raw bytes -- the same
      // outcome as when the length is known (cf. PGN 130846). Without this,
      // an unknown Key (e.g. PGN 130845) prints an empty Value despite the
      // bytes being present on the bus.
      if (*bits == 0 && !g_lengthValid && startBit < dataLen * 8)
      {
        *bits = dataLen * 8 - startBit;
      }
      r = fieldPrintBinary(field, fieldName, data, dataLen, startBit, bits);
    }
  }
  else
  {
    // The declared value runs past the end of the packet: the frame ended mid-record. This is the normal
    // way a repeating-to-end key/value group terminates -- the device packs as many records as fit and the
    // trailing one is cut off (e.g. a PGN 130822 Command 6 "Object Dump" whose object list exceeds the
    // 223-byte fast-packet limit). Most such truncations already stop silently because the field loop runs
    // out at a record boundary; when the cut instead lands inside a value field, skip that partial value
    // cleanly and stop rather than aborting the whole PGN. Consume the remaining bytes so the caller's loop
    // terminates.
    logDebug("PGN %u key-value: value for field %s runs past end of packet; stopping at the partial record\n",
             field->pgn ? field->pgn->pgn : 0,
             fieldName);
    g_skip = true;
    *bits  = (dataLen * 8 > startBit) ? (dataLen * 8 - startBit) : 0;
    r      = true;
  }

  g_ftf         = NULL;
  g_length      = 0;
  g_lengthValid = false;

  return r;
}
