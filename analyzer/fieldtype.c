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

#define FIELDTYPE_GLOBALS

#include "analyzer.h"

extern FieldType *getFieldType(const char *name)
{
  for (size_t i = 0; i < fieldTypeCount; i++)
  {
    if (strcmp(name, fieldTypeList[i].name) == 0)
    {
      return &fieldTypeList[i];
    }
  }
  logError("fieldType '%s' not found\n", name);
  return NULL;
}

static bool isPhysicalQuantityListed(const PhysicalQuantity *pq)
{
  for (size_t i = 0; i < ARRAY_SIZE(PhysicalQuantityList); i++)
  {
    if (PhysicalQuantityList[i] == pq)
    {
      return true;
    }
  }
  return false;
}

static double getMinRange(const char *name, uint32_t size, double resolution, bool sign, double offset)
{
  uint32_t highbit = (sign && offset == 0) ? (size - 1) : size;
  double   r;

  if (!sign || offset != 0)
  {
    r = offset * resolution;
  }
  else
  {
    // The full negative end: NMEA 2000 reserves its sentinels at the top
    // of the range only (DF84, an int16 at 0.004%, is -131.072% to
    // 131.056%: raw -32768 to 32764).
    // -2^highbit, in a double: 2^63 does not fit an int64_t.
    r = -ldexp(resolution, (int) highbit);
  }
  logDebug("%s bits=%u sign=%u res=%g offset=%g -> rangeMin %g\n", name, highbit, sign, resolution, offset, r);
  return r;
}


// Number of top-of-range values reserved as non-data sentinels, by bit width
// (NMEA 2000: Unknown / OutOfRange / Reserved). Authoritative source: Cassidy,
// "NMEA 2000 Explained" -- uint16 valid range is 0..65532, i.e. 3 reserved.
// https://web.archive.org/web/20151008123209/http://www.kvaser.com/wp-content/uploads/2014/08/nmea2000-explained-cassidy.pdf
extern uint8_t reservedCountForSize(uint32_t size)
{
  return (size >= 8) ? 3 : (size >= 4) ? 2 : (size >= 2) ? 1 : 0;
}

/*
 * Decimals a scaled number with this resolution prints with, worked out once per field rather than
 * per value (canboat#969). A resolution that is a whole number of 10^-p steps prints exactly with p
 * decimals: 0.01 -> 2, 0.004 -> 3, integers -> 0. Any other one -- a binary fraction, or a step an
 * SI conversion divided by 60 or 3.6e6 -- gets two more, so a value is off by under 1 % of a step
 * instead of up to half of one. Mirrors precision_for in the Rust output module.
 */
extern int decimalsForResolution(double resolution)
{
  int    precision = 0;
  double r         = resolution;

  if (!(r > 0.0) || isinf(r))
  {
    return 0;
  }
  while (r < 1.0)
  {
    precision++;
    r *= 10.0;
  }
  if (fabs(r - round(r)) > 1e-9 * r)
  {
    precision += 2;
  }
  return precision;
}

/*
 * The decimals x needs to be printed exactly (at most 9): 233.15 needs 2, -40.000000000000028
 * (233.15 - 273.15) none. Mirrors decimals_in in keel.
 */
static int decimalsIn(double x)
{
  double scaled = fabs(x);

  for (int p = 0; p < 9; p++)
  {
    if (fabs(scaled - round(scaled)) <= 1e-9 * fmax(scaled, 1.0))
    {
      return p;
    }
    scaled *= 10.0;
  }
  return 9;
}

extern const char *sentinelsName(Sentinels s)
{
  switch (s)
  {
    case SENTINEL_TOP_OF_RANGE:
      return "TopOfRange";
    case SENTINEL_NAN:
      return "NaN";
    case SENTINEL_EMPTY_STRING:
      return "EmptyString";
    case SENTINEL_VARIABLE:
      return "Variable";
    case SENTINEL_NONE:
    default:
      return "None";
  }
}

/*
 * The largest value a field of this width, sign, resolution and offset can
 * hold, less its `specialvalues` sentinels, raised to the highest value a
 * PAIR `lookup` names in the sentinel region.
 */
static double
getMaxRange(const char *name, uint32_t size, double resolution, bool sign, double offset, LookupInfo *lookup, uint8_t specialvalues)
{
  uint32_t highbit = (sign && offset == 0) ? (size - 1) : size;
  uint64_t maxValue;
  double   r;

  // highbit == 64 for a full-width 64-bit field; shifting a 64-bit value by 64
  // is undefined, so clamp to UINT64_MAX (== (1 << 64) - 1) in that case.
  maxValue = (highbit >= 64 ? UINT64_MAX : (UINT64_C(1) << highbit) - 1) - specialvalues;
  // A whole offset joins the integer maximum; one with a fraction (J1939's
  // -40 C is 233.15 K) is added as a double, in one step, as keel does.
  double wholeOffset = (offset == trunc(offset)) ? offset : 0.0;
  if (wholeOffset != 0.0)
  {
    maxValue += (int64_t) wholeOffset;
  }

  // A lookup naming values in the sentinel region raises rangeMax, as keel does: Fusion's SiriusXM Com State
  // names 255, so 253 and 254 are values too. Only the region above maxValue can hold such a value.
  if (lookup != NULL && lookup->type == LOOKUP_TYPE_PAIR && lookup->function.pair != NULL && highbit < 64)
  {
    uint64_t v;

    for (v = (UINT64_C(1) << highbit) - 1 + (uint64_t) wholeOffset; v > maxValue; v--)
    {
      if (lookup->function.pair((size_t) v) != NULL)
      {
        maxValue = v;
        break;
      }
    }
  }

  r = ((double) maxValue + (offset - wholeOffset)) * resolution;
  logDebug(
      "%s bits=%u sign=%u maxValue=%" PRIu64 " res=%g offset=%g -> rangeMax %g\n", name, highbit, sign, maxValue, resolution, offset, r);
  return r;
}

// SI conversions for the units the database keeps as NMEA 2000 or common
// practice defines them. A value in `from` times mul / div is the value in `to`.
static const struct
{
  const char *from;
  const char *to;
  double      mul;
  double      div;
} siUnits[] = {
    {"kWh", "J", 3.6e6, 1.0},
    {"Ah", "C", 3600.0, 1.0},
    {"%", "ratio", 1.0, 100.0},
    {"ppm", "ratio", 1.0, 1e6},
    {"ppt", "ratio", 1.0, 1000.0},
    {"L", "m3", 1.0, 1000.0},
    {"L/h", "m3/s", 1.0, 3.6e6},
    {"km/h", "m/s", 1.0, 3.6},
    {"kg/h", "kg/s", 1.0, 3600.0},
    {"g/cm3", "kg/m3", 1000.0, 1.0},
    {"cP", "Pa.s", 1.0, 1000.0},
    {"Pa/hr", "Pa/s", 1.0, 3600.0},
    {"rpm", "Hz", 1.0, 60.0},
    {"semi-circle", "rad", Pi, 1.0},
    {"semi-circle/s", "rad/s", Pi, 1.0},
};

/* Scale a field's resolution, offset and range by mul / div, and set its unit. */
static void scaleUnit(Field *f, double mul, double div, const char *unit)
{
  f->resolution = f->resolution * mul / div;
  f->unitOffset = f->unitOffset * mul / div;
  f->rangeMin   = f->rangeMin * mul / div;
  f->rangeMax   = f->rangeMax * mul / div;
  f->unit       = unit;
  logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
}

/*
 * Convert a field to the units asked for: SI with -si, otherwise the practical
 * ones. Its range goes along, and an angle's stops at 2 pi, or pi when signed, in
 * both, so that a value being out of range does not depend on the units.
 */
void fixupUnit(Field *f)
{
  if (showSI)
  {
    if (strcmp(f->unit, "degC") == 0)
    {
      f->unitOffset += 273.15;
      f->rangeMin += 273.15;
      f->rangeMax += 273.15;
      f->unit = "K";
      logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
      return;
    }
    if (strcmp(f->unit, "rad") == 0)
    {
      if (f->hasSign)
      {
        f->rangeMin = max(f->rangeMin, -Pi);
        f->rangeMax = min(f->rangeMax, Pi);
      }
      else
      {
        f->rangeMax = min(f->rangeMax, 2 * Pi);
      }
      return;
    }
    // Latitude and longitude stay in degrees; only plain angles become radians.
    if (strcmp(f->unit, "deg") == 0 && f->ft != NULL && f->ft->physical != NULL && strcmp(f->ft->physical->name, "ANGLE") == 0)
    {
      scaleUnit(f, Pi, 180.0, "rad");
      return;
    }
    for (size_t i = 0; i < ARRAY_SIZE(siUnits); i++)
    {
      if (strcmp(f->unit, siUnits[i].from) == 0)
      {
        scaleUnit(f, siUnits[i].mul, siUnits[i].div, siUnits[i].to);
        return;
      }
    }
  }
  else // NOT SI
  {
    if (strcmp(f->unit, "C") == 0)
    {
      f->resolution /= 3600.0; // 3600 C = 1 Ah
      f->rangeMin /= 3600.0;
      f->rangeMax /= 3600.0;
      f->unit = "Ah";
      logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
    }
    else if (strcmp(f->unit, "Pa") == 0)
    {
      f->resolution /= 100000.0;
      f->rangeMin /= 100000.0;
      f->rangeMax /= 100000.0;
      f->precision = 3;
      f->unit      = "bar";
      logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
    }
    else if (strcmp(f->unit, "K") == 0 && !f->hasSign)
    {
      f->unitOffset += -273.15;
      f->rangeMin += -273.15;
      f->rangeMax += -273.15;
      f->unit = "C";
      logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
    }
    else if (strcmp(f->unit, "degC") == 0)
    {
      f->unit = "C"; // Celsius already; the same name as a converted K.
      logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
    }
    else if (strcmp(f->unit, "rad") == 0)
    {
      // An angle stops as in SI (and in keel, which converts the clamped SI
      // range), or a value's being out of range would depend on the units:
      // -187.7 deg and 375 deg are not angles.
      if (f->hasSign)
      {
        f->rangeMin = max(f->rangeMin, -Pi);
        f->rangeMax = min(f->rangeMax, Pi);
      }
      else
      {
        f->rangeMax = min(f->rangeMax, 2 * Pi);
      }
      f->resolution *= RadianToDegree;
      f->rangeMin *= RadianToDegree;
      f->rangeMax *= RadianToDegree;
      f->unit      = "deg";
      f->precision = 1;
      logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
    }
    else if (strcmp(f->unit, "rad/s") == 0)
    {
      f->resolution *= RadianToDegree;
      f->rangeMin *= RadianToDegree;
      f->rangeMax *= RadianToDegree;
      f->unit = "deg/s";
      logDebug("fixup <%s> to '%s'\n", f->name, f->unit);
    }
  }
}

static LookupInfo fieldtypeEnums[] = {
#define LOOKUP_TYPE_FIELDTYPE(type, length) {.name = xstr(type), .size = length, .function.pair = lookup##type},
#include LOOKUP_GENERATED_DATA
};

extern void fillFieldType(bool doUnitFixup)
{
  // Percolate fields from physical quantity to fieldtype
  for (size_t i = 0; i < fieldTypeCount; i++)
  {
    FieldType *ft = &fieldTypeList[i];

    if (ft->physical != NULL)
    {
      if (!isPhysicalQuantityListed(ft->physical))
      {
        logAbort("FieldType '%s' contains an unlisted physical quantity '%s'\n", ft->name, ft->physical->name);
      }
      if (ft->unit == NULL)
      {
        ft->unit = ft->physical->abbreviation;
        logDebug("Fieldtype '%s' inherits unit '%s' from physical type '%s'\n", ft->name, STRNULL(ft->unit), ft->physical->name);
      }
      if (ft->url == NULL)
      {
        ft->url = ft->physical->url;
      }
    }
    else if (ft->unit != NULL)
    {
      logAbort("FieldType '%s' has unit '%s' but no physical quantity\n", ft->name, ft->unit);
    }
  }

  // Percolate fields from base to derived field
  for (size_t i = 0; i < fieldTypeCount; i++)
  {
    FieldType *ft = &fieldTypeList[i];

    logDebug("filling '%s'\n", ft->name);

    if (ft->baseFieldType != NULL)
    {
      FieldType *base = getFieldType(ft->baseFieldType);

      if (base == NULL)
      {
        logAbort("invalid baseFieldType '%s' found in FieldType '%s'\n", ft->baseFieldType, ft->name);
      }
      if (base > ft)
      {
        logAbort("invalid baseFieldType '%s' must be ordered before FieldType '%s'\n", ft->baseFieldType, ft->name);
      }
      ft->baseFieldTypePtr = base;

      // Inherit parent fields
      if (ft->physical == NULL)
      {
        ft->physical = base->physical;
      }
      if (ft->hasSign == Null && base->hasSign != Null)
      {
        ft->hasSign = base->hasSign;
      }
      if (ft->unit == NULL && base->unit != NULL)
      {
        ft->unit = base->unit;
        logDebug("Fieldtype '%s' inherits unit '%s' from base type '%s'\n", ft->name, ft->unit, base->name);
      }
      if (ft->size == 0 && base->size != 0)
      {
        ft->size = base->size;
        logDebug("Fieldtype '%s' inherits size %u from base type '%s'\n", ft->name, ft->size, base->name);
      }
      if (ft->resolution == 0.0 && base->resolution != 0.0)
      {
        ft->resolution = base->resolution;
        logDebug("Fieldtype '%s' inherits resolution %g from base type '%s'\n", ft->name, ft->resolution, base->name);
      }
      else if (ft->resolution != 0.0 && base->resolution != 0.0 && ft->resolution != base->resolution)
      {
        logAbort("Cannot overrule resolution %g in '%s' with %g in '%s'\n", base->resolution, base->name, ft->resolution, ft->name);
      }
      if (ft->pf == NULL)
      {
        ft->pf = base->pf;
      }
    }

    if (ft->pf == NULL)
    {
      logAbort("FieldType '%s' has no print function\n", ft->name);
    }

    // Set the field range
    if (ft->size != 0 && ft->resolution != 0.0 && ft->hasSign != Null && ft->rangeMax == 0.0)
    {
      ft->rangeMin = getMinRange(ft->name, ft->size, ft->resolution, ft->hasSign == True, ft->offset);
      ft->rangeMax
          = getMaxRange(ft->name, ft->size, ft->resolution, ft->hasSign == True, ft->offset, NULL, reservedCountForSize(ft->size));
    }
    else
    {
      ft->rangeMin = nan("");
      ft->rangeMax = nan("");
    }
  }

  for (size_t i = 0; i < pgnListSize; i++)
  {
    uint32_t    pgn   = pgnList[i].pgn;
    const char *pname = pgnList[i].description;
    size_t      j;

    for (j = 0; pgnList[i].fieldList[j].name != NULL; j++)
    {
      Field     *f = &pgnList[i].fieldList[j];
      FieldType *ft;

      if (f->fieldType == NULL)
      {
        logAbort("PGN %u '%s' field '%s' contains NULL fieldType\n", pgn, pname, f->name);
      }
      ft = getFieldType(f->fieldType);
      if (ft == NULL)
      {
        logAbort("PGN %u '%s' field '%s' contains invalid fieldType '%s'\n", pgn, pname, f->name, f->fieldType);
      }
      f->ft = ft;

      if ((ft->hasSign == True && f->hasSign == false) || (ft->hasSign == False && f->hasSign == true))
      {
        logAbort(
            "PGN %u '%s' field '%s' contains different sign attribute than fieldType '%s'\n", pgn, pname, f->name, f->fieldType);
      }

      if (f->resolution == 0.0)
      {
        f->resolution = ft->resolution;
      }
      if (ft->resolution != 0.0 && ft->resolution != f->resolution)
      {
        logAbort("Cannot overrule resolution %g in '%s' with %g in PGN %u field '%s'\n",
                 ft->resolution,
                 ft->name,
                 f->resolution,
                 pgnList[i].pgn,
                 f->name);
      }

      if (ft->size != 0 && f->size == 0)
      {
        f->size = ft->size;
      }
      if (ft->size != 0 && ft->size != f->size)
      {
        logAbort(
            "Cannot overrule size %d in '%s' with %d in PGN %u field '%s'\n", ft->size, ft->name, f->size, pgnList[i].pgn, f->name);
      }

      if (ft->offset != 0.0 && f->offset == 0.0)
      {
        f->offset = ft->offset;
      }
      if (ft->offset != f->offset)
      {
        logAbort("Cannot overrule offset %g in '%s' with %g in PGN %u field '%s'\n",
                 ft->offset,
                 ft->name,
                 f->offset,
                 pgnList[i].pgn,
                 f->name);
      }

      if (ft->unit != NULL && f->unit == NULL)
      {
        f->unit = ft->unit;
      }
      if (f->unit != NULL && ft->unit != NULL && strcmp(f->unit, ft->unit) != 0
          && !(strcmp(f->unit, "deg") == 0 && strcmp(ft->unit, "rad") == 0))
      {
        logAbort("PGN %u '%s' field '%s' contains different unit attribute ('%s') than fieldType '%s' ('%s')\n",
                 pgn,
                 pname,
                 f->name,
                 f->unit,
                 f->fieldType,
                 ft->unit);
      }

      if (isnan(f->rangeMax) || f->rangeMax == 0.0)
      {
        f->rangeMin = ft->rangeMin;
        f->rangeMax = ft->rangeMax;
      }
      // The whole steps of an offset are added to the raw value; its
      // fraction is added after scaling, along with any unit conversion.
      f->unitOffset = (f->offset - trunc(f->offset)) * f->resolution;
      if (doUnitFixup && f->unit != NULL && f->resolution != 0.0)
      {
        fixupUnit(f);
      }
      if (f->precision == 0)
      {
        f->precision = decimalsForResolution(f->resolution);
      }
      // An offset with a fraction needs its decimals too, in the printed
      // unit: 233.15 K needs 2, but -40 C (233.15 - 273.15) none.
      if (f->offset != trunc(f->offset))
      {
        int d = decimalsIn(trunc(f->offset) * f->resolution + f->unitOffset);

        if (d > f->precision)
        {
          f->precision = d;
        }
      }
      if (f->hasMatchValue)
      {
        pgnList[i].hasMatchFields = true;
      }

      logDebug("%s size=%u res=%g sign=%u rangeMax=%g\n", f->name, f->size, f->resolution, ft->hasSign, f->rangeMax);

      uint8_t bySize = reservedCountForSize(f->size);
      uint8_t count  = (f->reservedOverride != 0) ? (uint8_t) (f->reservedOverride - 1) : bySize;

      // Compute the range when it is still unset (using the resolved reserved count). Fields that
      // set an explicit .rangeMax (e.g. the "all values valid" idiom) keep it.
      if (f->size != 0 && f->resolution != 0.0 && ft->hasSign != Null && isnan(f->rangeMax))
      {
        f->rangeMin = getMinRange(f->name, f->size, f->resolution, f->hasSign, f->offset);
        f->rangeMax = getMaxRange(f->name, f->size, f->resolution, f->hasSign, f->offset, &f->lookup, count);
      }

      // Number of top-of-range sentinels (Unknown / OutOfRange / Reserved). An explicit
      // SPECIAL_VALUES() override wins. Otherwise the count is the gap between the raw bit-width
      // maximum and the field's raw rangeMax, capped at the width-derived count. The raw rangeMax
      // is the bit pattern that decodes to rangeMax: rangeMax already includes the field's offset
      // (Peukert Exponent's 1.0..1.5 is raw 0..250 plus 500) and the unit offset (K to C in Metric,
      // and the fraction of an offset such as J1939's 233.15 K), so both come off: the offset's whole
      // steps, and the unit offset. This makes it
      // follow a rangeMax that was pulled up: a field spanning its full UNSIGNED width reserves
      // none (the "all values valid" idiom). (keel also raises rangeMax to the greatest key of a
      // LOOKUP that names values in the sentinel region; getMaxRange does not, but a named value is
      // printed by name all the same.) The threshold is the full UNSIGNED width (2^size - 1) so it is
      // independent of sign and of display-unit fixups: a signed field, or a field whose rangeMax
      // was clamped to a rounder display value (e.g. an angle to 360 deg), never reaches it and so
      // keeps its full count -- matching the value the decoder strips. 64-bit fields can't be
      // distinguished by double precision, so they rely on the override.
      if (f->reservedOverride != 0)
      {
        f->reservedCount = count;
      }
      else if (f->size != 0 && f->size < 64 && f->resolution > 0.0 && !isnan(f->rangeMax))
      {
        uint64_t rawMax      = (UINT64_C(1) << f->size) - 1;
        double   rawRangeMax = (f->rangeMax - f->unitOffset) / f->resolution - trunc(f->offset) + 0.5;

        if (rawRangeMax >= (double) rawMax)
        {
          f->reservedCount = 0;
        }
        else
        {
          uint64_t gap     = rawMax - (rawRangeMax < 0.0 ? 0 : (uint64_t) rawRangeMax);
          f->reservedCount = (uint8_t) CB_MIN(gap, (uint64_t) bySize);
        }
      }
      else
      {
        f->reservedCount = bySize;
      }

      f->pgn   = &pgnList[i];
      f->order = j + 1;
    }
    if (pgnList[i].type == PACKET_FAST && !ALLOW_PGN_FAST_PACKET(pgn))
    {
      logAbort("PGN %u '%s' is outside fast-packet range\n", pgn, pgnList[i].description);
    }
#ifndef J1939
    /* NMEA 2000 reserves 0x10000-0x1EFFF for fast-packet PGNs. J1939 has no
     * fast-packet: any of its PGNs can be a single frame (or ISO TP). */
    if (pgnList[i].type != PACKET_FAST && !ALLOW_PGN_SINGLE_FRAME(pgn))
    {
      logError("PGN %u '%s' is outside single-frame range\n", pgn, pgnList[i].description);
    }
#endif
    if (pgnList[i].repeatingCount1 != 0 && pgnList[i].repeatingStart1 == 0)
    {
      logAbort("PGN %u '%s' has no way to determine repeating field set 1\n", pgn, pgnList[i].description);
    }
    if (pgnList[i].repeatingCount2 != 0 && pgnList[i].repeatingStart2 == 0)
    {
      logAbort("PGN %u '%s' has no way to determine repeating field set 2\n", pgn, pgnList[i].description);
    }

    if (pgnList[i].interval == 0)
    {
      pgnList[i].complete |= PACKET_INTERVAL_UNKNOWN;
    }

    if (j == 0 && pgnList[i].complete == PACKET_COMPLETE)
    {
      logError("Internal error: PGN %d '%s' does not have fields.\n", pgnList[i].pgn, pgnList[i].description);
      exit(2);
    }
    pgnList[i].fieldCount = j;
    logDebug("PGN %u '%s' has %zu fields\n", pgnList[i].pgn, pname, j);
  }

  for (size_t i = 0; i < ARRAY_SIZE(fieldtypeEnums); i++)
  {
    uint32_t maxValue = (1 << fieldtypeEnums[i].size) - 1;

    for (size_t j = 0; j < maxValue; j++)
    {
      /* DISCARD */ (fieldtypeEnums[i].function.pair)(j); // Initialize all internal fields on init
    }
  }

  logDebug("Filled all fieldtypes\n");
}

extern void fillFieldTypeLookupField(Field *f, const char *lookup, const size_t key, const char *str, const char *ft)
{
  f->ft = getFieldType(ft);
  if (f->ft == NULL)
  {
    logAbort("LookupFieldType %s(%zu) contains an invalid fieldtype '%s'\n", lookup, key, ft);
  }
  f->unit       = f->ft->unit;
  f->resolution = f->ft->resolution;
  f->hasSign    = f->ft->hasSign == True;
  if (f->size == 0)
  {
    f->size = f->ft->size;
  }
  f->name = str;
  if (f->unit != NULL)
  {
    fixupUnit(f);
  }
  // No range to check below: the value is read at whatever width its key's
  // length gives, not the field type's, so the field type's rangeMin does not
  // apply. Set after fixupUnit, which would clamp a NaN to -pi. (Left at zero,
  // every negative reading would be out of range.) Nor does a rangeMax: 0 is
  // none, but fixupUnit shifts it when it converts degrees Celsius to K.
  f->rangeMin = nan("");
  f->rangeMax = 0.0;
  if (f->precision == 0)
  {
    f->precision = decimalsForResolution(f->resolution);
  }

  logDebug("fillFieldTypeLookupField(Field, lookup='%s', key=%zu, str='%s', ft='%s' unit='%s' bits=%u\n",
           lookup,
           key,
           str,
           ft,
           STRNULL(f->unit),
           f->size);
}
