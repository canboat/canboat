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

#define GLOBALS
#include "analyzer.h"

#include <errno.h>
#include <limits.h>

#include "parse.h"

enum RawFormats
{
  RAWFORMAT_UNKNOWN,
  RAWFORMAT_PLAIN,
  RAWFORMAT_FAST,
  RAWFORMAT_PLAIN_OR_FAST,
  RAWFORMAT_PLAIN_MIX_FAST,
  RAWFORMAT_AIRMAR,
  RAWFORMAT_SEASMART,
  RAWFORMAT_GARMIN_CSV1,
  RAWFORMAT_GARMIN_CSV2,
  RAWFORMAT_YDWG02,
  RAWFORMAT_ACTISENSE_N2K_ASCII,
  RAWFORMAT_MXPGN,
  RAWFORMAT_ACTISENSE_MXPGN
};

enum RawFormats format = RAWFORMAT_UNKNOWN;

const char *RAW_FORMAT_STR[] = {"UNKNOWN",
                                "PLAIN",
                                "FAST",
                                "PLAIN_OR_FAST",
                                "PLAIN_MIX_FAST",
                                "AIRMAR",
                                "SEASMART",
                                "GARMIN_CSV1",
                                "GARMIN_CSV2",
                                "YDWG02",
                                "ACTISENSE_N2K_ASCII",
                                "MXPGN",
                                "ACTISENSE_MXPGN"};

enum MultiPackets
{
  MULTIPACKETS_COALESCED,
  MULTIPACKETS_SEPARATE
};

enum MultiPackets multiPackets = MULTIPACKETS_SEPARATE;

typedef struct
{
  size_t   size;
  uint8_t  data[FASTPACKET_MAX_SIZE];
  uint32_t frames;    // Bit is one when frame is received
  uint32_t allFrames; // Bit is one when frame needs to be present
  int      pgn;
  int      src;
  uint8_t  seq;
  uint8_t  otherSeqs; // Other sequence counters seen for this pgn and src since the last frame, one bit each
  bool     used;
} Packet;

#define REASSEMBLY_BUFFER_SIZE (64)

Packet reassemblyBuffer[REASSEMBLY_BUFFER_SIZE];

// ISO 11783-3 Transport Protocol reassembly. Newer devices (a NEON GPS is the
// trigger for this code) wrap PGNs too large even for fast-packet's 223-byte
// ceiling (e.g. PGN 129540 with a large satellite list) in ISO TP instead:
// PGN 60416 (TP.CM) announces the transfer (BAM = broadcast, no ACK; RTS =
// addressed, with a CTS handshake we don't participate in as a passive
// monitor), PGN 60160 (TP.DT) carries the payload in 7-byte chunks with a
// 1-based sequence number. Both PGNs are already decoded individually
// elsewhere in pgn.h; here they are swallowed and replaced with a single
// synthesized frame for the target PGN, the same way fast-packet frames are
// reassembled above.
#define PGN_ISO_TP_CM (60416)
#define PGN_ISO_TP_DT (60160)
#define ISO_TP_CM_BAM (32)
#define ISO_TP_CM_RTS (16)
#define ISO_TP_CM_EOMA (19)
#define ISO_TP_CM_ABORT (255)
#define ISO_TP_SLOTS (64)

typedef struct
{
  bool     used;
  uint8_t  src;
  uint8_t  dst;
  uint8_t  prio;
  uint32_t targetPgn;
  size_t   totalSize;
  uint8_t  packets;
  bool     broadcast; // BAM, not RTS
  uint8_t  highest;   // Highest sequence number received
  uint32_t age;       // Order in which the slots were claimed
  uint32_t received[(ISOTP_MAX_PACKETS + 31) / 32]; // Bit n is one when sequence n+1 has been received
  char     timestamp[DATE_LENGTH];
  uint8_t  data[ISOTP_MAX_SIZE];
} TpSlot;

TpSlot tpSlotBuffer[ISO_TP_SLOTS];

bool       showRaw       = false;
bool       showData      = false;
bool       showBytes     = false;
bool       showAllBytes  = false;
bool       showJson      = false;
bool       showJsonEmpty = false;
size_t     g_fieldsEndBit = 0; // Bit after the last field printFields read
bool       showJsonValue = false;
bool       showVersion   = true;
bool       fixedTime     = false; // -fixtime in effect (test mode)
bool       showSI        = false; // Output everything in strict SI units
bool       showCamel     = false;
GeoFormats showGeo       = GEO_DD;

char *sep = " ";
char  closingBraces[16]; // } and ] chars to close sentence in JSON mode, otherwise empty string

int    onlyPgnList[16];
int    onlyPgn  = 0;
int    onlySrc  = -1;
int    onlyDst  = -1;
int    clockSrc = -1;
size_t heapSize = 0;

int g_variableFieldRepeat[2]; // Actual number of repetitions
int g_variableFieldIndex;

static uint16_t currentDate = UINT16_MAX;
static uint32_t currentTime = UINT32_MAX;

static enum RawFormats detectFormat(const char *msg);

/* How many leading NMEA 0183 lines that hold no frame leave the format open. */
#define MAX_UNDECIDED 1000
static unsigned int undecided;

static bool isNmea0183(const char *msg)
{
  return msg[0] == '$' || msg[0] == '!' || msg[0] == '\\';
}

/*
 * Parse the value of -src or -dst. It must be a whole decimal number from 0 to 255:
 * strtol() alone would also take leading whitespace, a sign, or trailing junk.
 * Aborts with a message naming the option when it is not.
 */
static int parseAddressFilter(const char *option, const char *value)
{
  char *end;
  long  address = strtol(value, &end, 10);
  if (!isdigit((unsigned char) value[0]) || *end != '\0' || address < 0 || address > UINT8_MAX)
  {
    logAbort("Invalid address for %s: '%s' (expected 0 to 255)\n", option, value);
  }
  return (int) address;
}
static bool            isMsgAllowed(const RawMessage *msg);
static bool            isTargetPgnAllowed(uint32_t pgn);
static void            printCanFormat(RawMessage *msg);
static void            handleIsoTpCm(const RawMessage *msg);
static void            handleIsoTpDt(const RawMessage *msg);
static bool            printField(const Field   *field,
                                  const char    *fieldName,
                                  const uint8_t *data,
                                  size_t         dataLen,
                                  size_t         startBit,
                                  size_t        *bits,
                                  bool           allowKey);
static void            printCanRaw(const RawMessage *msg);
static void            showBuffers(void);
static unsigned int    getMessageByteCount(const char *const msg);

/*
 * Parse a PGN filter argument. It must be a whole positive decimal number that fits
 * in an int: strtol() alone would also take leading whitespace, a sign, or trailing
 * junk, and a value too big for an int would wrap. Returns 0 when it is not one.
 */
static int parsePgnFilter(const char *value)
{
  char *end;
  long  pgn;

  if (!isdigit((unsigned char) value[0]))
  {
    return 0;
  }
  errno = 0;
  pgn   = strtol(value, &end, 10);
  if (errno == ERANGE || *end != '\0' || pgn <= 0 || pgn > INT_MAX)
  {
    return 0;
  }
  return (int) pgn;
}

/*
 * Report the argument that could not be parsed, print the command line help and exit(1).
 */
static void usage(char **argv, char **av)
{
  printf("Unknown or invalid argument %s\n", av[0]);
  printf("Usage: %s [[-raw] [-json [-empty] [-nv] [-camel]] [-data] [-debug] [-d] [-q] [-si] [-geo {dd|dm|dms}] "
         "[-quirk gps-rollover[=<device>,...|=all]] "
         "-format <fmt> "
         "[-src <src> | -dst <dst> | <pgn>]] ["
#ifndef SKIP_SETSYSTEMCLOCK
         "-clocksrc <src> | "
#endif
         "-version\n",
         argv[0]);
  printf("     -json             Output in json format, for program consumption. Empty values are skipped\n");
  printf("     -empty            Modified json format where empty values are shown as NULL, trailing reserved\n"
         "                       and spare fields are shown, and bytes no field covers are shown as \"trailing\"\n");
  printf("     -nv               Modified json format where lookup values are shown as name, value pair\n");
  printf("     -camel            Show fieldnames in normalCamelCase\n");
  printf("     -ignore-checksum  Accept $PCDIN and $MXPGN sentences whose checksum is wrong\n");
  printf("     -d                Print logging from level ERROR, INFO and DEBUG\n");
  printf("     -q                Print logging from level ERROR\n");
  printf("     -si               Show values in strict SI units: degrees Kelvin, rotation in radians/sec, rpm as Hz, litres as m3, "
         "percentages as ratios, etc.\n");
  printf("     -geo dd           Print geographic format in dd.dddddd format\n");
  printf("     -geo dm           Print geographic format in dd.mm.mmm format\n");
  printf("     -geo dms          Print geographic format in dd.mm.sss format\n");
  printf("     -quirk gps-rollover\n");
  printf("                       Correct GNSS dates (PGN 129029, 129033, and 126992 from a GPS source) from a\n");
  printf("                       receiver that never handled the GPS week rollover and reports one or two\n");
  printf("                       1024-week epochs in the past. Off by default; do not use it when replaying\n");
  printf("                       a capture made before April 2019.\n");
  printf("     -quirk gps-rollover=<device>[,<device>...]\n");
  printf("                       As above, and also correct every date the listed devices stamp from that\n");
  printf("                       clock, e.g. a DSC radio's Date of Receipt. A device is a source address (4),\n");
  printf("                       its manufacturer code and unique number (1851:491603), or its ISO NAME in\n");
  printf("                       hex (0x...). The latter two need the device's PGN 60928 Address Claim to\n");
  printf("                       have been seen. 'all' corrects every date on the bus.\n");
#ifndef SKIP_SETSYSTEMCLOCK
  printf("     -clocksrc         Set the systemclock from time info from this NMEA source address\n");
#endif
  printf("     -format <fmt>     Select a particular format, either: ");
  for (size_t i = 1; i < ARRAY_SIZE(RAW_FORMAT_STR); i++)
  {
    printf("%s, ", RAW_FORMAT_STR[i]);
  }
  printf("\n");
  printf("     -version          Print the version of the program and quit\n");
  printf("\nThe following options are used to debug the analyzer:\n");
  printf("     -raw              Print the PGN in a format suitable to be fed to analyzer again (in standard raw format)\n");
  printf("     -data             Print the PGN three times: in hex, ascii and analyzed\n");
  printf("     -debug            Print raw value per field\n");
  printf("     -debugdata        Print raw value per pgn\n");
  printf("     -fixtime str      Print str as timestamp in logging\n");
  printf("\n");
  exit(1);
}

/*
 * Parse the options, then decode every raw message read from stdin (or -file) and
 * print it as text or JSON, keeping only those that pass the -src, -dst and PGN filters.
 */
int main(int argc, char **argv)
{
  int    r;
  char   msg[MAX_MSG_LINE_LENGTH];
  FILE  *file = stdin;
  int    ac   = argc;
  char **av   = argv;

  setProgName(argv[0]);

  for (; ac > 1; ac--, av++)
  {
    if (strcasecmp(av[1], "-version") == 0)
    {
      printf("%s\n", VERSION);
      exit(0);
    }
    else if (strcasecmp(av[1], "-schema-version") == 0)
    {
      printf("%s\n", SCHEMA_VERSION);
      exit(0);
    }
    else if (strcasecmp(av[1], "-camel") == 0)
    {
      // ids (camelName/camelDescription) are compiled into the generated
      // tables; this only selects them for output
      showCamel = true;
    }
    else if (strcasecmp(av[1], "-raw") == 0)
    {
      showRaw = true;
    }
    else if (strcasecmp(av[1], "-debug") == 0)
    {
      showJsonEmpty = true;
      showBytes     = true;
    }
    else if (strcasecmp(av[1], "-debugdata") == 0)
    {
      showJsonEmpty = true;
      showAllBytes  = true;
    }
    else if (strcasecmp(av[1], "-d") == 0)
    {
      setLogLevel(LOGLEVEL_DEBUG);
    }
    else if (strcasecmp(av[1], "-q") == 0)
    {
      setLogLevel(LOGLEVEL_ERROR);
    }
    else if (ac > 2 && strcasecmp(av[1], "-geo") == 0)
    {
      if (strcasecmp(av[2], "dd") == 0)
      {
        showGeo = GEO_DD;
      }
      else if (strcasecmp(av[2], "dm") == 0)
      {
        showGeo = GEO_DM;
      }
      else if (strcasecmp(av[2], "dms") == 0)
      {
        showGeo = GEO_DMS;
      }
      else
      {
        usage(argv, av + 1);
      }
      ac--;
      av++;
    }
    else if (ac > 2 && strcasecmp(av[1], "-quirk") == 0)
    {
      if (strncasecmp(av[2], "gps-rollover", 12) == 0 && (av[2][12] == '\0' || av[2][12] == '='))
      {
        g_quirkGpsRollover.enabled = true;
        if (av[2][12] == '=' && !parseGpsRolloverDevices(av[2] + 13))
        {
          usage(argv, av + 1);
        }
      }
      else
      {
        usage(argv, av + 1);
      }
      ac--;
      av++;
    }
    else if (strcasecmp(av[1], "-si") == 0)
    {
      showSI = true;
    }
    else if (strcasecmp(av[1], "-nosi") == 0)
    {
      showSI = false;
    }
    else if (strcasecmp(av[1], "-json") == 0)
    {
      showJson = true;
    }
    else if (strcasecmp(av[1], "-empty") == 0)
    {
      showJsonEmpty = true;
      showJson      = true;
    }
    else if (strcasecmp(av[1], "-nv") == 0)
    {
      showJsonValue = true;
      showJson      = true;
    }
    else if (strcasecmp(av[1], "-data") == 0)
    {
      showData = true;
    }
    else if (strcasecmp(av[1], "-ignore-checksum") == 0)
    {
      parseIgnoreChecksum = true;
    }
    else if (ac > 2 && strcasecmp(av[1], "-fixtime") == 0)
    {
      setFixedTimestamp(av[2]);
      fixedTime = true;
      showVersion = false;
      ac--;
      av++;
    }
    else if (ac > 2 && strcasecmp(av[1], "-src") == 0)
    {
      onlySrc = parseAddressFilter(av[1], av[2]);
      ac--;
      av++;
    }
    else if (ac > 2 && strcasecmp(av[1], "-dst") == 0)
    {
      onlyDst = parseAddressFilter(av[1], av[2]);
      ac--;
      av++;
    }
#ifndef SKIP_SETSYSTEMCLOCK
    else if (ac > 2 && strcasecmp(av[1], "-clocksrc") == 0)
    {
      clockSrc = (int) parseNumberOption(av[1], av[2], 0, 255);
      ac--;
      av++;
    }
#endif
    else if (ac > 2 && strcasecmp(av[1], "-file") == 0)
    {
      file = fopen(av[2], "r");
      if (!file)
      {
        logAbort("Cannot open file %s\n", av[2]);
      }
      ac--;
      av++;
    }
    else if (ac > 2 && strcasecmp(av[1], "-format") == 0)
    {
      // CHETCO is the old name of SEASMART.
      const char *name = strcasecmp(av[2], "CHETCO") == 0 ? "SEASMART" : av[2];

      for (size_t i = 1; i < ARRAY_SIZE(RAW_FORMAT_STR); i++)
      {
        if (strcasecmp(name, RAW_FORMAT_STR[i]) == 0)
        {
          format = (enum RawFormats) i;
          if (format != RAWFORMAT_PLAIN && format != RAWFORMAT_PLAIN_OR_FAST && format != RAWFORMAT_PLAIN_MIX_FAST
              && format != RAWFORMAT_YDWG02 && format != RAWFORMAT_MXPGN && format != RAWFORMAT_ACTISENSE_MXPGN)
          {
            multiPackets = MULTIPACKETS_COALESCED;
          }
          break;
        }
      }
      if (format == RAWFORMAT_UNKNOWN)
      {
        logAbort("Unknown message format '%s'\n", av[2]);
      }
      ac--;
      av++;
    }

    else
    {
      int prn = parsePgnFilter(av[1]);
      if (prn > 0 && onlyPgn < ARRAY_SIZE(onlyPgnList))
      {
        onlyPgnList[onlyPgn++] = prn;
        if (onlyPgn == 1)
        {
          logInfo("Only logging PGN %d\n", prn);
        }
        else
        {
          logInfo("and PGN %d\n", prn);
        }
      }
      else
      {
        usage(argv, av + 1);
      }
    }
  }

  if (!showJson)
  {
    logInfo("N2K packet analyzer\n" COPYRIGHT);
  }
  else if (showVersion)
  {
    /* "protocol" names the PGN table the records are decoded against: the
     * same PGN number means different things on NMEA 2000 and J1939. A
     * banner without it (before 8.4) is NMEA 2000.
     */
    printf("{\"version\":\"%s\",\"units\":\"%s\",\"protocol\":\"%s\",\"showLookupValues\":%s",
           VERSION,
           showSI ? "si" : "std",
#ifdef J1939
           "j1939",
#else
           "nmea2000",
#endif
           showJsonValue ? "true" : "false");
    if (showCamel)
    {
      printf(",\"showUniqueId\":true");
    }
    printf("}\n");
  }

  fillLookups();
  fillFieldType(true);
  checkPgnList();

  while (fgets(msg, sizeof(msg) - 1, file))
  {
    RawMessage m;

    if (*msg == 0 || *msg == '\r' || *msg == '\n' || *msg == '#')
    {
      if (*msg == '#')
      {
        if (strncmp(msg + 1, "SHOWBUFFERS", STRSIZE("SHOWBUFFERS")) == 0)
        {
          showBuffers();
        }
        else if (format == RAWFORMAT_UNKNOWN && strncmp(msg, CANBOAT_FORMAT_HEADER_PREFIX, STRSIZE(CANBOAT_FORMAT_HEADER_PREFIX)) == 0)
        {
          const char *fmt = msg + STRSIZE(CANBOAT_FORMAT_HEADER_PREFIX);

          if (strncasecmp(fmt, "CHETCO", STRSIZE("CHETCO")) == 0)
          {
            fmt = "SEASMART"; // the old name
          }
          for (size_t i = 1; i < ARRAY_SIZE(RAW_FORMAT_STR); i++)
          {
            if (strncasecmp(fmt, RAW_FORMAT_STR[i], strlen(RAW_FORMAT_STR[i])) == 0)
            {
              format = (enum RawFormats) i;
              if (format != RAWFORMAT_PLAIN && format != RAWFORMAT_PLAIN_OR_FAST && format != RAWFORMAT_PLAIN_MIX_FAST
                  && format != RAWFORMAT_YDWG02 && format != RAWFORMAT_MXPGN && format != RAWFORMAT_ACTISENSE_MXPGN)
              {
                multiPackets = MULTIPACKETS_COALESCED;
              }
              logInfo("Format set to %s by header\n", RAW_FORMAT_STR[i]);
              break;
            }
          }
        }
      }

      continue;
    }

    if (format == RAWFORMAT_UNKNOWN)
    {
      format = detectFormat(msg);
      if (format == RAWFORMAT_UNKNOWN && isNmea0183(msg) && undecided < MAX_UNDECIDED)
      {
        // An NMEA 0183 sentence that holds no frame leaves the format open, for a
        // while: a MiniPlex stream may start with $GPRMC before its first $MXPGN.
        undecided++;
        continue;
      }
      if (format == RAWFORMAT_GARMIN_CSV1 || format == RAWFORMAT_GARMIN_CSV2)
      {
        // Skip first line containing header line
        continue;
      }
    }

    logDebug("IN: %s\n", msg);

    switch (format)
    {
      case RAWFORMAT_PLAIN_OR_FAST:
        if (getMessageByteCount(msg) <= 8)
        {
          r = parseRawFormatPlain(msg, &m, showJson);
          logDebug("plain_or_fast: plain r=%d\n", r);
        }
        else
        {
          r = parseRawFormatFast(msg, &m, showJson);
          if (r >= 0)
          {
            format       = RAWFORMAT_FAST;
            multiPackets = MULTIPACKETS_COALESCED;
            logDebug("plain_or_fast: fast r=%d\n", r);
          }
        }
        break;

      case RAWFORMAT_PLAIN_MIX_FAST:
        if (getMessageByteCount(msg) <= 8)
        {
          r = parseRawFormatPlain(msg, &m, showJson);
          logDebug("plain_or_fast: plain r=%d\n", r);
        }
        else
        {
          r = parseRawFormatFast(msg, &m, showJson);
          logDebug("plain_or_fast: fast r=%d\n", r);
        }
        break;

      case RAWFORMAT_PLAIN:
        r = parseRawFormatPlain(msg, &m, showJson);
        break;

      case RAWFORMAT_FAST:
        r = parseRawFormatFast(msg, &m, showJson);
        break;

      case RAWFORMAT_AIRMAR:
        r = parseRawFormatAirmar(msg, &m, showJson);
        break;

      case RAWFORMAT_SEASMART:
        r = parseRawFormatSeaSmart(msg, &m, showJson);
        if (r == 1)
        {
          continue; // another NMEA 0183 sentence, no message
        }
        break;

      case RAWFORMAT_GARMIN_CSV1:
      case RAWFORMAT_GARMIN_CSV2:
        r = parseRawFormatGarminCSV(msg, &m, showJson, format == RAWFORMAT_GARMIN_CSV2);
        break;

      case RAWFORMAT_YDWG02:
        r = parseRawFormatYDWG02(msg, &m, showJson);
        break;

      case RAWFORMAT_ACTISENSE_N2K_ASCII:
        r = parseRawFormatActisenseN2KAscii(msg, &m, showJson);
        break;

      case RAWFORMAT_MXPGN:
      case RAWFORMAT_ACTISENSE_MXPGN:
        r = parseRawFormatMxpgn(msg, &m, showJson, format == RAWFORMAT_ACTISENSE_MXPGN);
        if (r == 1)
        {
          continue; // another NMEA 0183 sentence, no frame
        }
        break;

      default:
        logError("Unknown message format\n");
        exit(1);
    }

    if (r == 0)
    {
      // A record without a timestamp (canboat format-message writes an
      // empty first field) gets the receive time, or -fixtime's string,
      // as the Rust analyzer does.
      if (m.timestamp[0] == '\0')
      {
        char now[DATE_LENGTH];

        snprintf(m.timestamp, sizeof(m.timestamp), "%s", fmtNow(now));
      }
      if (isMsgAllowed(&m))
      {
        printCanFormat(&m);
        printCanRaw(&m);
      }
      else if (m.pgn == PGN_ISO_TP_CM && m.len > 0 && (m.data[0] == ISO_TP_CM_EOMA || m.data[0] == ISO_TP_CM_ABORT))
      {
        // Ends a transfer the other way, which -src or -dst may have let
        // through; prints nothing.
        handleIsoTpCm(&m);
      }
    }
    else
    {
      logError("Unknown message error %d: '%s'\n", r, msg);
    }
  }

  return 0;
}

static unsigned int getMessageByteCount(const char *const msg)
{
  const char  *p;
  int          r;
  unsigned int len;

  p = strchr(msg, ',');
  if (p)
  {
    r = sscanf(p, ",%*u,%*u,%*u,%*u,%u,%*x,%*x,%*x,%*x,%*x,%*x,%*x,%*x,%*x", &len);
    if (r >= 1)
    {
      return len;
    }
  }
  return 0;
}

static enum RawFormats detectFormat(const char *const msg)
{
  const char  *p;
  unsigned int len;

  p = msg;
  if (*p == '\\')
  {
    p = strchr(p + 1, '\\');
    p = p ? p + 1 : msg;
  }
  if ((p[0] == '$' && strlen(p) > 7 && strncmp(p + 3, "PGN,", 4) == 0) || strncmp(p, "$PSMDNC,", 8) == 0
      || strncmp(p, "$PSMDNP,", 8) == 0)
  {
    logInfo("Detected ShipModul MiniPlex $MXPGN protocol with one line per frame\n");
    multiPackets = MULTIPACKETS_SEPARATE;
    return RAWFORMAT_MXPGN;
  }

  if (strncmp(p, "$PCDIN,", 7) == 0)
  {
    logInfo("Detected SeaSmart ($PCDIN) protocol with all data on one line\n");
    multiPackets = MULTIPACKETS_COALESCED;
    return RAWFORMAT_SEASMART;
  }

  if (isNmea0183(p))
  {
    // Another NMEA 0183 sentence ($GPRMC, $PSMDSTAT, ...): no frame, and not
    // a PLAIN or FAST line, however its commas fall.
    return RAWFORMAT_UNKNOWN;
  }

  if (strcmp(msg, "Sequence #,Timestamp,PGN,Name,Manufacturer,Remote Address,Local Address,Priority,Single Frame,Size,Packet\n")
      == 0)
  {
    logInfo("Detected Garmin CSV protocol with relative timestamps\n");
    multiPackets = MULTIPACKETS_COALESCED;
    return RAWFORMAT_GARMIN_CSV1;
  }

  if (strcmp(msg,
             "Sequence #,Month_Day_Year_Hours_Minutes_Seconds_msTicks,PGN,Processed PGN,Name,Manufacturer,Remote Address,Local "
             "Address,Priority,Single Frame,Size,Packet\n")
      == 0)
  {
    logInfo("Detected Garmin CSV protocol with absolute timestamps\n");
    multiPackets = MULTIPACKETS_COALESCED;
    return RAWFORMAT_GARMIN_CSV2;
  }

  p = strchr(msg, ' ');
  if (p && (p[1] == '-' || p[2] == '-'))
  {
    logInfo("Detected Airmar protocol with all data on one line\n");
    multiPackets = MULTIPACKETS_COALESCED;
    return RAWFORMAT_AIRMAR;
  }

  len = getMessageByteCount(msg);
  if (len > 0)
  {
    if (len > 8)
    {
      logInfo("Detected FAST format with all frames on one line\n");
      multiPackets = MULTIPACKETS_COALESCED;
      return RAWFORMAT_FAST;
    }
    logInfo("Assuming PLAIN_OR_FAST format with one line per frame or one line per message\n");
    return RAWFORMAT_PLAIN_OR_FAST;
  }

  {
    int  a, b, c, d, f;
    char e;
    if (sscanf(msg, "%d:%d:%d.%d %c %02X ", &a, &b, &c, &d, &e, &f) == 6 && (e == 'R' || e == 'T'))
    {
      logInfo("Detected YDWG-02 protocol with one line per frame\n");
      multiPackets = MULTIPACKETS_SEPARATE;
      return RAWFORMAT_YDWG02;
    }
  }

  {
    int a, b, c, d;
    if (sscanf(msg, "A%d.%d %x %x ", &a, &b, &c, &d) == 4 || sscanf(msg, "A%d %x %x ", &a, &b, &c) == 3)
    {
      logInfo("Detected Actisense N2K Ascii protocol with all frames on one line\n");
      multiPackets = MULTIPACKETS_COALESCED;
      return RAWFORMAT_ACTISENSE_N2K_ASCII;
    }
  }

  return RAWFORMAT_UNKNOWN;
}

static bool isMsgAllowed(const RawMessage *msg)
{
  // The CANboat startup record embeds the build version, which changes on every
  // release. Drop it in test mode (-fixtime) so golden outputs stay stable.
  if (fixedTime && msg->pgn == CANBOAT_BEM)
  {
    return false;
  }
  if (onlySrc >= 0 && onlySrc != msg->src)
  {
    return false;
  }
  if (onlyDst >= 0 && onlyDst != msg->dst)
  {
    return false;
  }
  if (onlyPgn > 0)
  {
    // ISO Transport Protocol frames must always reach printCanFormat so the
    // reassembler can see them, even when the user filtered on a different
    // PGN - the target PGN is checked separately, via isTargetPgnAllowed(),
    // once a transfer completes.
    if (msg->pgn == PGN_ISO_TP_CM || msg->pgn == PGN_ISO_TP_DT)
    {
      return true;
    }
    for (int i = 0; i < onlyPgn; i++)
    {
      if (onlyPgnList[i] == msg->pgn)
      {
        return true;
      }
    }
    return false;
  }
  return true;
}

static bool isTargetPgnAllowed(uint32_t pgn)
{
  if (onlyPgn == 0)
  {
    return true;
  }
  for (int i = 0; i < onlyPgn; i++)
  {
    if (onlyPgnList[i] == (int) pgn)
    {
      return true;
    }
  }
  return false;
}

static void printCanRaw(const RawMessage *msg)
{
  size_t i;
  FILE  *f = stdout;
  char   ts[DATE_LENGTH];

  if (showJson)
  {
    f = stderr;
  }

  if (showRaw && (!onlyPgn || onlyPgn == msg->pgn))
  {
    normalizeTimestamp(msg->timestamp, ts, sizeof(ts));
    fprintf(f, "%s,%u,%u,%u,%u,%u", ts, msg->prio, msg->pgn, msg->src, msg->dst, msg->len);
    for (i = 0; i < msg->len; i++)
    {
      fprintf(f, ",%02x", msg->data[i]);
    }
    putc('\n', f);
  }
}

void setSystemClock(void)
{
#ifndef SKIP_SETSYSTEMCLOCK
  static uint16_t prevDate        = UINT16_MAX;
  static uint32_t prevTime        = UINT32_MAX;
  const uint32_t  unitspersecond  = 10000;
  const uint32_t  microsperunit   = 100;
  const uint32_t  microspersecond = 1000000;
  const uint32_t  secondsperday   = 86400;
  struct timeval  now;
  struct timeval  gps;
  struct timeval  delta;
  struct timeval  olddelta;

#ifdef HAS_ADJTIME
  const int maxDelta = 30;
#else
  const int maxDelta = 1;
#endif

  logDebug("setSystemClock = %u/%u\n", currentDate, currentTime);

  if (prevDate == UINT16_MAX)
  {
    logDebug("setSystemClock: first time\n");
    prevDate = currentDate;
    prevTime = currentTime;
    return;
  }
  if (prevTime == currentTime && prevDate == currentDate)
  {
    logDebug("System clock not changed\n");
    return;
  }

  if (gettimeofday(&now, 0))
  {
    logError("Can't get system clock\n");
    return;
  }

  gps.tv_sec  = currentDate * secondsperday + currentTime / unitspersecond;
  gps.tv_usec = (currentTime % unitspersecond) * microsperunit;

  if (gps.tv_sec < now.tv_sec - maxDelta || gps.tv_sec > now.tv_sec + maxDelta)
  {
    if (settimeofday(&gps, 0))
    {
      logError("Failed to adjust system clock to %" PRIu64 "/%06ld\n", (uint64_t) gps.tv_sec, (long) gps.tv_usec);
      return;
    }
    logDebug("Set system clock to %" PRIu64 "/%06ld\n", (uint64_t) gps.tv_sec, (long) gps.tv_usec);
    return;
  }

#ifdef HAS_ADJTIME

  delta.tv_sec  = 0;
  delta.tv_usec = gps.tv_usec - now.tv_usec + microspersecond * (gps.tv_sec - now.tv_sec);

  if (delta.tv_usec < 2000 && delta.tv_usec > -2000)
  {
    logDebug("Forget about small system clock skew %ld\n", (long) delta.tv_usec);
    return;
  }

  if (adjtime(&delta, &olddelta))
  {
    logError("Failed to adjust system clock by %ld usec\n", (long) delta.tv_usec);
    return;
  }

  if (isLogLevelEnabled(LOG_DEBUG))
  {
    logDebug("Now = %" PRIu64 "/%06ld ", (uint64_t) now.tv_sec, (long) now.tv_usec);
    logDebug("GPS = %" PRIu64 "/%06ld ", (uint64_t) gps.tv_sec, (long) gps.tv_usec);
    logDebug("Adjusting system clock by %ld usec\n", (long) delta.tv_usec);
    if (olddelta.tv_sec || olddelta.tv_usec)
    {
      logDebug("(Old delta not yet completed %" PRIu64 "/%ld\n", (uint64_t) olddelta.tv_sec, (long) olddelta.tv_usec);
    }
  }

#endif
#endif
}

static void showBuffers(void)
{
  size_t  buffer;
  Packet *p;

  for (buffer = 0; buffer < REASSEMBLY_BUFFER_SIZE; buffer++)
  {
    p = &reassemblyBuffer[buffer];

    if (p->used)
    {
      logError("ReassemblyBuffer[%zu] PGN %u: size %zu frames=%x mask=%x\n", buffer, p->pgn, p->size, p->frames, p->allFrames);
    }
    else
    {
      logDebug("ReassemblyBuffer[%zu]: inUse=false\n", buffer);
    }
  }
}

// A frame with sequence counter seq arrived for this pgn and src. Drop their
// incomplete messages that have now seen two other counters since their last
// frame: the counter has only eight values, so the frames they hold would
// otherwise be joined to a later message that reuses it (canboat#1278). One
// other counter is not enough: a gateway that delivers frames out of order can
// mix the end of a message with the start of the next.
static void dropStalePackets(uint32_t pgn, uint8_t src, uint8_t seq)
{
  for (size_t buffer = 0; buffer < REASSEMBLY_BUFFER_SIZE; buffer++)
  {
    Packet *p = &reassemblyBuffer[buffer];

    if (!p->used || p->pgn != (int) pgn || p->src != src)
    {
      continue;
    }
    if (p->seq == seq)
    {
      p->otherSeqs = 0;
      continue;
    }
    p->otherSeqs |= (uint8_t) (1 << (seq >> 5));
    if ((p->otherSeqs & (p->otherSeqs - 1)) != 0) // more than one bit set
    {
      logError("Received incomplete fast packet PGN %u from source %u\n", pgn, src);
      p->used   = false;
      p->frames = 0;
    }
  }
}

static void printCanFormat(RawMessage *msg)
{
  const Pgn *pgn;
  size_t     buffer;
  Packet    *p;

  if (msg->pgn == PGN_ISO_TP_CM)
  {
    handleIsoTpCm(msg);
    return;
  }
  if (msg->pgn == PGN_ISO_TP_DT)
  {
    handleIsoTpDt(msg);
    return;
  }

  pgn = searchForPgn(msg->pgn);
  if (multiPackets == MULTIPACKETS_SEPARATE && pgn == NULL)
  {
    pgn = searchForUnknownPgn(msg->pgn);
  }
  if (multiPackets == MULTIPACKETS_COALESCED || !pgn || pgn->type != PACKET_FAST || msg->len > 8)
  {
    // No reassembly needed
    printPgn(msg, msg->data, msg->len, showData, showJson);
    return;
  }

  if (msg->len == 0)
  {
    // No header byte, so no sequence counter to act on
    logError("Fast packet PGN %u from source %u is empty; ignoring\n", msg->pgn, msg->src);
    return;
  }

  // Fast packet requires re-asssembly
  // We only get here if we know for sure that the PGN is fast-packet
  // Possibly it is of unknown length when the PGN is unknown.

  uint32_t frame = msg->data[0] & 0x1f;
  uint32_t seq   = msg->data[0] & 0xe0;

  dropStalePackets(msg->pgn, msg->src, (uint8_t) seq);

  for (buffer = 0; buffer < REASSEMBLY_BUFFER_SIZE; buffer++)
  {
    p = &reassemblyBuffer[buffer];

    if (p->used && p->pgn == msg->pgn && p->src == msg->src && p->seq == seq)
    {
      // Found existing slot
      break;
    }
  }
  if (buffer == REASSEMBLY_BUFFER_SIZE)
  {
    // Find a free slot
    for (buffer = 0; buffer < REASSEMBLY_BUFFER_SIZE; buffer++)
    {
      p = &reassemblyBuffer[buffer];
      if (!p->used)
      {
        break;
      }
    }
    if (buffer == REASSEMBLY_BUFFER_SIZE)
    {
      logError("Out of reassembly buffers; ignoring PGN %u\n", msg->pgn);
      return;
    }
    p->used   = true;
    p->src    = msg->src;
    p->pgn    = msg->pgn;
    p->frames = 0;
    p->seq    = seq;

    p->otherSeqs = 0;
  }

  {
    // YDWG can receive frames out of order, so handle this.
    size_t idx      = (frame == 0) ? 0 : FASTPACKET_BUCKET_0_SIZE + (frame - 1) * FASTPACKET_BUCKET_N_SIZE;
    size_t frameLen = (frame == 0) ? FASTPACKET_BUCKET_0_SIZE : FASTPACKET_BUCKET_N_SIZE;
    size_t msgIdx   = (frame == 0) ? FASTPACKET_BUCKET_0_OFFSET : FASTPACKET_BUCKET_N_OFFSET;

    if ((p->frames & (UINT32_C(1) << frame)) != 0)
    {
      logError("Received incomplete fast packet PGN %u from source %u\n", msg->pgn, msg->src);
      p->frames = 0;
    }

    if (frame == 0)
    {
      // Frame 0 declares the payload size and thus the mask of required
      // frame indices. Frames already held in the slot are ambiguous: an
      // out-of-order retransmission must survive (see recombine-frames.in),
      // but the body of a previous burst whose frame 0 was lost must not —
      // completing against it would emit a payload gluing this frame 0
      // onto the previous message's body, and a size mismatch would leave
      // p->frames a strict superset of p->allFrames so the slot never
      // completes again. The tell is completion: a genuinely reordered
      // burst completes on a later index, stale leftovers would complete
      // the moment frame 0 lands. Discard held bits exactly when they
      // would complete the mask this frame declares. (allFrames == 1 is
      // exempt: a <= 6 byte payload legitimately completes on frame 0
      // alone, using no held data.)
      size_t   size = msg->data[1];
      uint32_t allFrames;

      if (size > FASTPACKET_MAX_SIZE)
      {
        size = FASTPACKET_MAX_SIZE;
      }
      allFrames = (uint32_t) ((UINT64_C(1) << (1 + (size / 7))) - 1);

      if (p->frames != 0 && allFrames != 1 && ((p->frames | UINT32_C(1)) & allFrames) == allFrames)
      {
        logError("Received incomplete fast packet PGN %u from source %u\n", msg->pgn, msg->src);
        p->frames = 0;
      }
      p->size      = size;
      p->allFrames = allFrames;
    }

    if (msg->len > msgIdx)
    {
      size_t available = msg->len - msgIdx;
      if (available < frameLen)
      {
        memcpy(&p->data[idx], &msg->data[msgIdx], available);
        memset(&p->data[idx + available], 0xff, frameLen - available);
      }
      else
      {
        memcpy(&p->data[idx], &msg->data[msgIdx], frameLen);
      }
    }
    else
    {
      memset(&p->data[idx], 0xff, frameLen);
    }
    p->frames |= UINT32_C(1) << frame;

    logDebug("Using buffer %zu for reassembly of PGN %u: size %zu frame %u sequence %u idx=%zu frames=%x mask=%x\n",
             buffer,
             msg->pgn,
             p->size,
             frame,
             seq,
             idx,
             p->frames,
             p->allFrames);
    if (p->frames == p->allFrames)
    {
      // Received all data
      printPgn(msg, p->data, p->size, showData, showJson);
      p->used   = false;
      p->frames = 0;
    }
  }
}

// The slot of the session from src to dst, or NULL. A source can broadcast one
// transfer while it sends another to a single device, so both addresses count.
static TpSlot *findTpSlot(uint8_t src, uint8_t dst)
{
  for (size_t i = 0; i < ISO_TP_SLOTS; i++)
  {
    if (tpSlotBuffer[i].used && tpSlotBuffer[i].src == src && tpSlotBuffer[i].dst == dst)
    {
      return &tpSlotBuffer[i];
    }
  }
  return NULL;
}

// Close the session from src to dst, if it is for this PGN
static void closeTpSlot(uint8_t src, uint8_t dst, uint32_t pgn)
{
  TpSlot *p = findTpSlot(src, dst);

  if (p != NULL && p->targetPgn == pgn)
  {
    p->used = false;
  }
}

// Handle a PGN 60416 TP.CM frame. BAM and RTS open a fresh session for this
// source and destination; Abort, from either side, closes one down, as does
// the receiver's end of message (EOMA); CTS is a peer response to an RTS
// session we, as a passive monitor, don't participate in and is ignored.
static void handleIsoTpCm(const RawMessage *msg)
{
  static uint32_t nextAge = 0;

  TpSlot  *p;
  uint8_t  control;
  uint32_t totalSize;
  uint8_t  packets;
  uint32_t targetPgn;

  if (msg->len == 0)
  {
    logError("ISO TP CM frame from source %u is empty; ignoring\n", msg->src);
    return;
  }

  control = msg->data[0];

  if (control != ISO_TP_CM_BAM && control != ISO_TP_CM_RTS && control != ISO_TP_CM_EOMA && control != ISO_TP_CM_ABORT)
  {
    return;
  }

  if (msg->len < 8)
  {
    logError("ISO TP CM frame from source %u has %u bytes (need 8); ignoring\n", msg->src, msg->len);
    return;
  }

  totalSize = (uint32_t) msg->data[1] + ((uint32_t) msg->data[2] << 8);
  packets   = msg->data[3];
  targetPgn = (uint32_t) msg->data[5] + ((uint32_t) msg->data[6] << 8) + ((uint32_t) msg->data[7] << 16);

  if (control == ISO_TP_CM_ABORT)
  {
    // Either side can abort. The PGN tells the transfer from one the other way
    // between the same two devices.
    closeTpSlot(msg->src, msg->dst, targetPgn);
    closeTpSlot(msg->dst, msg->src, targetPgn);
    return;
  }
  if (control == ISO_TP_CM_EOMA)
  {
    // The receiver has it all, so nothing more will come: what we still miss
    // must not be filled in by a later transfer. A sender ignores one with
    // another size, so that ends nothing.
    p = findTpSlot(msg->dst, msg->src);
    if (p != NULL && p->totalSize == totalSize && p->packets == packets)
    {
      closeTpSlot(msg->dst, msg->src, targetPgn);
    }
    return;
  }

  if (packets == 0 || totalSize == 0 || totalSize > ISOTP_MAX_SIZE)
  {
    logError("ISO TP CM frame from source %u declares implausible size=%u packets=%u; ignoring\n", msg->src, totalSize, packets);
    return;
  }

  // One transfer at a time runs from a source to a destination, so a new CM
  // restarts their session. Otherwise claim a free slot, or the oldest one.
  p = findTpSlot(msg->src, msg->dst);
  if (p == NULL)
  {
    p = &tpSlotBuffer[0];
    for (size_t i = 0; i < ISO_TP_SLOTS && p->used; i++)
    {
      if (!tpSlotBuffer[i].used || tpSlotBuffer[i].age < p->age)
      {
        p = &tpSlotBuffer[i];
      }
    }
  }

  p->age       = nextAge++;
  p->used      = true;
  p->src       = msg->src;
  p->dst       = msg->dst;
  p->prio      = msg->prio;
  p->targetPgn = targetPgn;
  p->totalSize = totalSize;
  p->packets   = packets;
  p->broadcast = (control == ISO_TP_CM_BAM);
  p->highest   = 0;
  memset(p->received, 0, sizeof(p->received));
  strncpy(p->timestamp, msg->timestamp, sizeof(p->timestamp) - 1);
  p->timestamp[sizeof(p->timestamp) - 1] = '\0';
  memset(p->data, 0xff, totalSize);

  logDebug("ISO TP: opened session for target PGN %u from source %u, %u bytes in %u packets\n",
           targetPgn,
           msg->src,
           totalSize,
           packets);
}

// Handle a PGN 60160 TP.DT frame. Copies the 7-byte chunk into the matching
// session's buffer at offset (seq - 1) * 7; synthesizes and decodes a frame
// for the target PGN the moment every declared sequence number has been
// seen. A DT frame with no matching open session (we may have missed the
// CM) is silently ignored.
static void handleIsoTpDt(const RawMessage *msg)
{
  TpSlot  *p;
  uint8_t  sequence;
  size_t   seqZeroBased;
  size_t   offset;
  size_t   end;
  size_t   copyLen;
  size_t   available;
  size_t   fullWords;
  size_t   partialBits;
  bool     allReceived;

  if (msg->len == 0)
  {
    logError("ISO TP DT frame from source %u is empty; ignoring\n", msg->src);
    return;
  }

  p = findTpSlot(msg->src, msg->dst);
  if (p == NULL)
  {
    logDebug("ISO TP DT frame from source %u with no open session; ignoring\n", msg->src);
    return;
  }

  sequence = msg->data[0];

  if (sequence == 0 || sequence > p->packets)
  {
    logError("ISO TP DT frame from source %u has sequence %u out of range 1..%u; ignoring\n", msg->src, sequence, p->packets);
    return;
  }

  // A broadcast sends each packet once and in order, so a sequence number that
  // doesn't go up is from a later transfer whose announcement was lost: it must
  // not fill this one's gaps. (An addressed transfer can send packets again
  // when asked to.)
  if (p->broadcast && sequence <= p->highest)
  {
    logDebug("ISO TP broadcast of PGN %u from source %u is incomplete: packet %u came after %u; dropping it\n",
             p->targetPgn,
             msg->src,
             sequence,
             p->highest);
    p->used = false;
    return;
  }
  if (sequence > p->highest)
  {
    p->highest = sequence;
  }

  seqZeroBased = (size_t) sequence - 1;
  p->received[seqZeroBased / 32] |= UINT32_C(1) << (seqZeroBased % 32);

  offset = seqZeroBased * FASTPACKET_BUCKET_N_SIZE;
  end    = offset + FASTPACKET_BUCKET_N_SIZE;
  if (end > p->totalSize)
  {
    end = p->totalSize;
  }
  copyLen   = (end > offset) ? end - offset : 0;
  available = (msg->len > 1) ? (size_t) msg->len - 1 : 0;
  if (copyLen > available)
  {
    copyLen = available;
  }
  if (copyLen > 0)
  {
    memcpy(&p->data[offset], &msg->data[1], copyLen);
  }

  // Complete iff every declared sequence number has arrived.
  fullWords   = p->packets / 32;
  partialBits = p->packets % 32;
  allReceived = true;
  for (size_t i = 0; i < fullWords; i++)
  {
    if (p->received[i] != UINT32_MAX)
    {
      allReceived = false;
      break;
    }
  }
  if (allReceived && partialBits > 0)
  {
    uint32_t mask = (UINT32_C(1) << partialBits) - 1;
    if ((p->received[fullWords] & mask) != mask)
    {
      allReceived = false;
    }
  }
  if (!allReceived)
  {
    return;
  }

  p->used = false;

  if (isTargetPgnAllowed(p->targetPgn))
  {
    RawMessage synthesized;

    memcpy(synthesized.timestamp, p->timestamp, sizeof(synthesized.timestamp));
    synthesized.prio = p->prio;
    synthesized.pgn  = p->targetPgn;
    synthesized.dst  = p->dst;
    synthesized.src  = p->src;
    synthesized.len  = 0; // unused here; printPgn takes data/length as separate arguments

    printPgn(&synthesized, p->data, (int) p->totalSize, showData, showJson);
  }
}

static void showBytesOrBits(const uint8_t *data, size_t startBit, size_t bits)
{
  int64_t     value;
  int64_t     maxValue;
  size_t      i;
  size_t      remaining_bits;
  const char *s;
  uint8_t     byte;

  logDebug("showBytesOrBits(%p, %zu, %zu)\n", data, startBit, bits);

  if (showJson)
  {
    size_t location = mlocation();

    if (location == 0 || mchr(location - 1) != '{')
    {
      mprintf(",");
    }
    mprintf("\"bytes\":\"");
  }
  else
  {
    mprintf(" (bytes = \"");
  }
  remaining_bits = bits;
  s              = "";
  for (i = 0; i < (bits + 7) >> 3; i++)
  {
    uint8_t byte = data[i];

    if (i == 0 && startBit != 0)
    {
      byte = byte >> startBit; // Shift off older bits
      if (remaining_bits + startBit < 8)
      {
        byte = byte & ((1 << remaining_bits) - 1);
      }
      byte = byte << startBit; // Shift zeros back in
      remaining_bits -= (8 - startBit);
    }
    else
    {
      if (remaining_bits < 8)
      {
        // only the lower remaining_bits should be used
        byte = byte & ((1 << remaining_bits) - 1);
      }
      remaining_bits -= 8;
    }
    mprintf("%s%2.02X", s, byte);
    s = " ";
  }
  mprintf("\"");

  if (startBit != 0 || ((bits & 7) != 0))
  {
    extractNumber(NULL, data, (bits + 7) >> 3, startBit, bits, &value, &maxValue);
    if (showJson)
    {
      mprintf(",\"bits\":\"");
    }
    else
    {
      mprintf(", bits = \"");
    }

    for (i = bits; i > 0;)
    {
      i--;
      byte = (value >> (i >> 3)) & 0xff;
      mprintf("%c", (byte & (1 << (i & 7))) ? '1' : '0');
    }
    mprintf("\"");
  }

  if (!showJson)
  {
    mprintf(")");
  }
}

static uint32_t   g_refPrn = 0; // Remember this over the entire set of fields
static const Pgn *g_refPgn = 0; // Remember this over the entire set of fields

static void fillGlobalsBasedOnField(const Field *field, const uint8_t *data, size_t dataLen, size_t startBit, size_t bits)
{
  int64_t value;
  int64_t maxValue;

  if (strcmp(field->name, "PGN") == 0)
  {
    extractNumber(NULL, data, dataLen, startBit, bits, &value, &maxValue);
    logDebug("Reference PGN = %" PRId64 "\n", value);
    g_refPrn = value;
    g_refPgn = NULL;
    return;
  }

  if (field->dynamicFieldLength)
  {
    extractNumber(NULL, data, dataLen, startBit, bits, &value, &maxValue);
    g_length      = value - field->dynamicFieldLengthOverhead;
    g_lengthValid = true;
    logDebug("for next field: length = %" PRId64 " (raw %" PRId64 ", overhead %u)\n",
             g_length,
             value,
             field->dynamicFieldLengthOverhead);
    return;
  }
}

/*
 * A fixed-width field the payload ends inside has no value: the bits that arrived are not the
 * number that was sent (a 32-bit longitude cut to 24 bits reads as another longitude). Binary
 * data and strings are read as far as they go, as Navico's 130821 sends only the text it has.
 */
static bool fieldIsCutShort(const Field *field, size_t dataLen, size_t startBit)
{
  size_t width = (field->size != 0) ? field->size : (field->ft != NULL ? field->ft->size : 0);
  size_t avail = dataLen * 8 - CB_MIN(startBit, dataLen * 8);

  // A value whose high bits sit further on (a J1939 DTC's SPN) is only whole with those bits too.
  if (width != 0 && field->continuationBits != 0)
  {
    width = CB_MAX(width, (size_t) field->continuationOffset + field->continuationBits);
  }
  if (width == 0 || width <= avail || field->ft == NULL)
  {
    return false;
  }
  return field->ft->pf != fieldPrintBinary && field->ft->pf != fieldPrintStringFix
         && field->ft->pf != fieldPrintStringLZ && field->ft->pf != fieldPrintStringLAU
         && field->ft->pf != fieldPrintVariable && field->ft->pf != fieldPrintKeyValue;
}

static bool printField(const Field   *field,
                       const char    *fieldName,
                       const uint8_t *data,
                       size_t         dataLen,
                       size_t         startBit,
                       size_t        *bits,
                       bool           allowKey)
{
  size_t bytes;
  double resolution;
  bool   r;

  if (fieldName == NULL)
  {
    // Defensive only: both callers pass a name. Key on the mode, not on
    // camelName presence - the generated tables set camelName everywhere.
    fieldName = (showCamel && field->camelName) ? field->camelName : (char *) field->name;
  }

  resolution = field->resolution;
  if (resolution == 0.0)
  {
    resolution = field->ft->resolution;
  }

  logDebug("PGN %u: printField(<%s>, \"%s\", ..., dataLen=%zu, data=%p, startBit=%zu) resolution=%g\n",
           field->pgn->pgn,
           field->name,
           fieldName,
           dataLen,
           data,
           startBit,
           field->resolution);

  if (field->size != 0 || field->ft != NULL)
  {
    *bits = (field->size != 0) ? field->size : field->ft->size;
    bytes = (*bits + 7) / 8;
    bytes = min(bytes, dataLen - startBit / 8);
    *bits = min(bytes * 8, *bits);
  }
  else
  {
    bytes = 0;
    *bits = 0;
  }

  if (field->continues)
  {
    // The high bits of an earlier field's value, already printed as part of it.
    return true;
  }

  fillGlobalsBasedOnField(field, data, dataLen, startBit, *bits);

  logDebug("PGN %u: printField <%s>, \"%s\": bits=%zu proprietary=%u refPgn=%u\n",
           field->pgn->pgn,
           field->name,
           fieldName,
           *bits,
           field->proprietary,
           g_refPrn);

  if (field->proprietary)
  {
    if (IS_PGN_PROPRIETARY(g_refPrn))
    {
      // proprietary, allow field
    }
    else
    {
      // standard PGN, skip field
      *bits = 0;
      return true;
    }
  }

  if (fieldIsCutShort(field, dataLen, startBit))
  {
    logDebug("PGN %u: printField <%s>: the payload ends inside it, skipping\n", field->pgn->pgn, field->name);
    g_skip = true; // not printed, also when this is a VARIABLE field's target
    return true;
  }

  if (field->ft != NULL && field->ft->pf != NULL)
  {
    size_t location            = mlocation();
    char  *oldSep              = sep;
    size_t oldClosingBracesLen = strlen(closingBraces);
    size_t location2           = 0;
    size_t location3;

    if (field->ft->pf != fieldPrintVariable)
    {
      if (showJson)
      {
        mprintf("%s\"%s\":", getSep(), fieldName);
        sep = ",";
        if (showBytes || showJsonValue)
        {
          location2 = mlocation();
        }
      }
      else
      {
        mprintf("%s %s = ", getSep(), fieldName);
        sep = ";";
      }
    }
    location3 = mlocation();
    logDebug(
        "PGN %u: printField <%s>, \"%s\": calling function for %s\n", field->pgn->pgn, field->name, fieldName, field->fieldType);
    g_skip = false;
    r      = (field->ft->pf)(field, fieldName, data, dataLen, startBit, bits);
    // if match fails, r == false. If field is not printed, g_skip == true
    logDebug("PGN %u: printField <%s>, \"%s\": result %d bits=%zu\n", field->pgn->pgn, field->name, fieldName, r, *bits);
    if (r && !g_skip)
    {
      if (location3 == mlocation() && !showBytes)
      {
        logError("PGN %u: field \"%s\" print routine did not print anything\n", field->pgn->pgn, field->name);
        r = false;
      }
      else if (field->ft->pf != fieldPrintVariable)
      {
        location3     = mlocation();
        bool endQuote = mchr(location3 - 1) == '}';
        if (endQuote)
        {
          mset(location3 - 1);
          location3--;
        }
        if (showBytes)
        {
          showBytesOrBits(data + (startBit >> 3), startBit & 7, *bits);
          if (showJson)
          {
            endQuote = true;
          }
        }
        if (showJsonValue && field->partOfPrimaryKey && allowKey)
        {
          mprintf(",\"key\":true");
          endQuote = true;
        }
        if (endQuote)
        {
          mprintf("}");
        }
      }
      if (location2 != 0)
      {
        location3 = mlocation();
        if (mchr(location3 - 1) == '}')
        {
          // Prepend {"value":
          minsert(location2, "{\"value\":");
        }
      }
    }
    if (!r || g_skip)
    {
      mset(location);
      sep                                = oldSep;
      closingBraces[oldClosingBracesLen] = '\0';
    }
    return r;
  }
  logError("PGN %u: no function found to print field '%s'\n", field->pgn->pgn, fieldName);
  return false;
}

/*
 * Print one message, as text or (showJson) a JSON record, with its fields
 * as the matching PGN definition gives them. Under -empty the JSON record
 * ends with "trailing", the bytes no field covers. Returns false when a
 * field could not be printed.
 */
bool printPgn(const RawMessage *msg, const uint8_t *data, int length, bool showData, bool showJson)
{
  const Pgn *pgn;

  size_t i;
  bool   r;
  size_t variableFields = 0; // How many variable fields remain (product of repetition count * # of fields)
  size_t baseBraces;
  char   ts[DATE_LENGTH];

  if (msg == NULL)
  {
    return false;
  }
  g_msgSrc = msg->src;
  if (msg->pgn == 60928 && length >= 8)
  {
    // The Address Claim payload is the device's 64-bit ISO NAME, little
    // endian; remembering it per source address lets -quirk name a device
    // by its NAME rather than by an address that may change tomorrow.
    g_isoName[msg->src] = 0;
    for (i = 0; i < 8; i++)
    {
      g_isoName[msg->src] |= ((uint64_t) data[i]) << (8 * i);
    }
  }
  normalizeTimestamp(msg->timestamp, ts, sizeof(ts));
  pgn = getMatchingPgn(msg->pgn, data, length);
  if (!pgn)
  {
    logAbort("No PGN definition found for PGN %u\n", msg->pgn);
  }

  if (showData)
  {
    FILE *f = stdout;

    if (showJson)
    {
      f = stderr;
    }

    fprintf(f, "%s %u %3u %3u %6u %s: ", ts, msg->prio, msg->src, msg->dst, msg->pgn, pgn->description);
    for (i = 0; i < length; i++)
    {
      fprintf(f, " %2.02X", data[i]);
    }
    putc('\n', f);

    fprintf(f, "%s %u %3u %3u %6u %s: ", ts, msg->prio, msg->src, msg->dst, msg->pgn, pgn->description);
    for (i = 0; i < length; i++)
    {
      fprintf(f, "  %c", isalnum(data[i]) ? data[i] : '.');
    }
    putc('\n', f);
  }
  if (showJson)
  {
    // The camel-id wrapper follows the -camel mode. This used to key on
    // camelDescription presence as a proxy, which wrapped pinned-id PGNs
    // even in plain JSON and broke down once the generated tables set
    // camelDescription on every PGN.
    if (showCamel)
    {
      mprintf("{\"%s\":", pgn->camelDescription);
    }
    mprintf("{\"timestamp\":\"%s\",\"prio\":%u,\"src\":%u,\"dst\":%u,\"pgn\":%u,\"description\":\"%s\"",
            ts,
            msg->prio,
            msg->src,
            msg->dst,
            msg->pgn,
            pgn->description);
    if (showAllBytes)
    {
      mprintf(",\"data\":\"");
      for (i = 0; i < length; i++)
      {
        mprintf("%2.02X", data[i]);
      }
      mprintf("\"");
    }
    if (showCamel)
    {
      strcpy(closingBraces, "}}");
    }
    else
    {
      strcpy(closingBraces, "}");
    }
    sep = ",\"fields\":{";
  }
  else
  {
    mprintf("%s %u %3u %3u %6u %s:", ts, msg->prio, msg->src, msg->dst, msg->pgn, pgn->description);
    sep = " ";
  }
  baseBraces = strlen(closingBraces);
  r          = printFields(pgn, data, length, showData, showJson, &variableFields);

  if (showJson)
  {
    size_t used = (g_fieldsEndBit + 7) >> 3;

    if (r && showJsonEmpty && used < (size_t) length)
    {
      // Under -empty, the bytes no field covers follow the fields, so that
      // the record holds the whole message.
      for (i = strlen(closingBraces); i > baseBraces;)
      {
        mprintf("%c", closingBraces[--i]);
      }
      closingBraces[baseBraces] = '\0';
      mprintf(",\"trailing\":\"");
      for (i = used; i < (size_t) length; i++)
      {
        mprintf("%s%02X", i > used ? " " : "", data[i]);
      }
      mprintf("\"");
    }
    for (i = strlen(closingBraces); i;)
    {
      mprintf("%c", closingBraces[--i]);
    }
  }
  mprintf("\n");

  if (r)
  {
    mwrite(stdout);
    if (variableFields > 0 && g_variableFieldRepeat[0] < UINT8_MAX)
    {
      logError("PGN %u has %zu missing fields in repeating set\n", msg->pgn, variableFields);
    }
  }
  else
  {
    if (!showJson)
    {
      mwrite(stdout);
    }
    mreset();
    logError("PGN %u analysis error\n", msg->pgn);
  }

  if (msg->pgn == 126992 && currentDate < UINT16_MAX && currentTime < UINT32_MAX && clockSrc == msg->src)
  {
    setSystemClock();
  }
  return r;
}

/*
 * Write repeating set `key` with no records as an empty JSON list, closing
 * the list before it if that is still open.
 */
static void printEmptyList(const char *key, bool *listOpen)
{
  if (*listOpen)
  {
    mprintf("}]");
    closingBraces[strlen(closingBraces) - 2] = '\0'; /* drop its "]}" */
    sep                                       = ",";
    *listOpen                                 = false;
  }
  mprintf("%s\"%s\":[]", getSep(), key);
}

/*
 * Print field `order` (1-based) of `pgn` at *startBit and move past it. In
 * text, a field of a repeating set gets its record number: "Value 2", or
 * "Value 2.3" for the third record of a nested set in the second record.
 */
static bool printNumberedField(const Pgn *pgn, size_t order, int outer, int inner, const uint8_t *data, int length, size_t *startBit, bool showJson)
{
  const Field *field = &pgn->fieldList[order - 1];
  char         fieldName[256];
  size_t       bits;
  size_t       len;

  snprintf(fieldName, sizeof(fieldName), "%s", (showCamel && field->camelName) ? field->camelName : field->name);
  if (outer >= 1 && !showJson)
  {
    len = strlen(fieldName);
    snprintf(fieldName + len, sizeof(fieldName) - len, "%s%d", showCamel ? "_" : " ", outer);
    if (inner >= 1)
    {
      len = strlen(fieldName);
      snprintf(fieldName + len, sizeof(fieldName) - len, "%s%d", showCamel ? "_" : ".", inner);
    }
  }
  if (!printField(field, fieldName, data, length, *startBit, &bits, true))
  {
    return false;
  }
  *startBit += bits;
  return true;
}

/*
 * printFields for a PGN whose second repeating set is nested in the first
 * (repeatingParent2): each record of set 1 holds the records of set 2, as
 * many as set 2's count field in that record says. In JSON they are the
 * record's "list2". Set 1 repeats as often as its count field says, or until
 * the data runs out.
 */
static bool printNestedFields(const Pgn *pgn, const uint8_t *data, int length, bool showJson)
{
  const size_t start1 = pgn->repeatingStart1;
  const size_t end1   = start1 + pgn->repeatingCount1; // first field after set 1
  const size_t start2 = pgn->repeatingStart2;
  const size_t end2   = start2 + pgn->repeatingCount2; // first field after set 2
  size_t       startBit = 0;
  size_t       order;
  int          outer;
  int          inner;
  int          records;
  bool         listOpen = false;

  g_variableFieldRepeat[0] = 255;
  g_variableFieldRepeat[1] = 0;
  g_ftf                    = NULL;
  g_length                 = 0;
  g_lengthValid            = false;

  for (order = 1; order < start1; order++)
  {
    if ((startBit >> 3) >= (size_t) length)
    {
      break;
    }
    if (!printNumberedField(pgn, order, 0, 0, data, length, &startBit, showJson))
    {
      return false;
    }
  }

  for (outer = 1; (startBit >> 3) < (size_t) length; outer++)
  {
    if ((pgn->repeatingField1 != 255 && outer > g_variableFieldRepeat[0])
        || fieldIsCutShort(&pgn->fieldList[start1 - 1], length, startBit))
    {
      break;
    }
    if (showJson)
    {
      if (listOpen)
      {
        mprintf("},{");
      }
      else
      {
        mprintf("%s\"list\":[{", getSep());
        strcat(closingBraces, "]}");
        listOpen = true;
      }
      sep = "";
    }
    for (order = start1; order < start2; order++)
    {
      if (!printNumberedField(pgn, order, outer, 0, data, length, &startBit, showJson))
      {
        return false;
      }
    }

    // The count was read anew in this record.
    records = g_variableFieldRepeat[1];
    if (showJson)
    {
      mprintf("%s\"list2\":[", getSep());
    }
    for (inner = 1; inner <= records; inner++)
    {
      if ((startBit >> 3) >= (size_t) length || fieldIsCutShort(&pgn->fieldList[start2 - 1], length, startBit))
      {
        break;
      }
      if (showJson)
      {
        mprintf("%s{", inner > 1 ? "}," : "");
        sep = "";
      }
      for (order = start2; order < end2; order++)
      {
        if (!printNumberedField(pgn, order, outer, inner, data, length, &startBit, showJson))
        {
          return false;
        }
      }
    }
    if (showJson)
    {
      mprintf("%s]", inner > 1 ? "}" : "");
      sep = ",";
    }

    for (order = end2; order < end1; order++)
    {
      if (!printNumberedField(pgn, order, outer, 0, data, length, &startBit, showJson))
      {
        return false;
      }
    }
  }

  if (showJson)
  {
    if (listOpen)
    {
      mprintf("}]");
      closingBraces[strlen(closingBraces) - 2] = '\0'; /* drop the list's "]}" */
      sep                                       = ",";
    }
    else
    {
      mprintf("%s\"list\":[]", getSep());
    }
  }

  g_fieldsEndBit = startBit;
  return true;
}

/*
 * Print the fields of `pgn` from `data`, as text or (showJson) JSON, with
 * each repeating set as a list of records. In JSON, a set the PGN defines
 * but the message has no records for is written as an empty list.
 * `variableFields` counts the repeating-set fields left to print. Returns
 * false, and stops, at the first field that could not be printed.
 */
extern bool printFields(const Pgn *pgn, const uint8_t *data, int length, bool showData, bool showJson, size_t *variableFields)
{
  size_t  i;
  size_t  bits;
  size_t  startBit;
  int     repetition;
  char    fieldName[256];
  uint8_t variableFieldStart;
  uint8_t variableFieldCount;
  bool    listOpen       = false;
  bool    listWritten[2] = {false, false};

  bool r = true;

  logDebug("fieldCount=%d repeatingStart1=%" PRIu8 "\n", pgn->fieldCount, pgn->repeatingStart1);

  if (pgn->repeatingParent2 != 0)
  {
    *variableFields = 0;
    return printNestedFields(pgn, data, length, showJson);
  }

  g_variableFieldRepeat[0] = 255; // Can be overridden by '# of parameters'
  g_variableFieldRepeat[1] = 0;   // Can be overridden by '# of parameters'
  repetition               = 0;
  *variableFields          = 0;

  // Start each PGN with clean dynamic-field state. Two ways stale state can leak into a fresh message:
  //  - g_ftf: probing candidate PGNs in getMatchingPgn() can leave it pointing at a UINT16/etc. field, which
  //    would make the first DYNAMIC_FIELD_VALUE of a PGN that has no preceding DYNAMIC_FIELD_KEY (e.g. the
  //    PGN 130823 / 130822 directory records) decode its raw bytes as that stale type.
  //  - g_length/g_lengthValid: a DYNAMIC_FIELD_LENGTH sets these for the following DYNAMIC_FIELD_VALUE, but if a
  //    message is truncated right after the length field (the value field is never reached) the flag survives and
  //    the next message's first value inherits a bogus length -> spurious "insufficient bytes".
  // Both are always re-established within a well-formed message (Key/length field before each Value), so clearing
  // them here only discards cross-message leakage.
  g_ftf         = NULL;
  g_length      = 0;
  g_lengthValid = false;

  for (i = 0, startBit = 0; (startBit >> 3) < length; i++)
  {
    const Field *field = &pgn->fieldList[i];

    if (*variableFields == 0)
    {
      repetition = 0;
    }

    if (pgn->repeatingCount1 > 0 && field->order == pgn->repeatingStart1 && repetition == 0)
    {
      listWritten[0] = true;
      if (g_variableFieldRepeat[0] == 0 || fieldIsCutShort(field, length, startBit))
      {
        // A count of 0 means no records: any bytes left are padding.
        if (showJson)
        {
          printEmptyList("list", &listOpen);
        }
        if (g_variableFieldRepeat[0] != 0)
        {
          break; // no list item to open
        }
        i += pgn->repeatingCount1 - 1;
        continue;
      }
      if (showJson)
      {
        mprintf("%s\"list\":[{", getSep());
        strcat(closingBraces, "]}");
        sep      = "";
        listOpen = true;
      }
      // Only now is g_variableFieldRepeat set
      *variableFields    = pgn->repeatingCount1 * g_variableFieldRepeat[0];
      variableFieldCount = pgn->repeatingCount1;
      variableFieldStart = pgn->repeatingStart1;
      repetition         = 1;
    }
    if (pgn->repeatingCount2 > 0 && field->order == pgn->repeatingStart2 && repetition == 0)
    {
      listWritten[1] = true;
      if (g_variableFieldRepeat[1] == 0 || fieldIsCutShort(field, length, startBit))
      {
        if (showJson)
        {
          printEmptyList("list2", &listOpen);
        }
        if (g_variableFieldRepeat[1] != 0)
        {
          break;
        }
        i += pgn->repeatingCount2 - 1;
        continue;
      }
      if (showJson)
      {
        if (listOpen)
        {
          mprintf("}],\"list2\":[{");
        }
        else
        {
          mprintf("%s\"list2\":[{", getSep());
          strcat(closingBraces, "]}");
        }
        sep      = "";
        listOpen = true;
      }
      // Only now is g_variableFieldRepeat set
      *variableFields    = pgn->repeatingCount2 * g_variableFieldRepeat[1];
      variableFieldCount = pgn->repeatingCount2;
      variableFieldStart = pgn->repeatingStart2;
      repetition         = 1;
    }

    if (*variableFields > 0)
    {
      if (i + 1 == variableFieldStart + variableFieldCount)
      {
        i     = variableFieldStart - 1;
        field = &pgn->fieldList[i];
        if (fieldIsCutShort(field, length, startBit))
        {
          break; // the payload ends inside the next item's first field: leave the item out
        }
        repetition++;
        if (showJson)
        {
          mprintf("},{");
          sep = "";
        }
      }
      logDebug("variableFields: repetition=%d field=%zu variableFieldStart=%" PRIu8 " variableFieldCount=%" PRIu8
               " remaining=%zu\n",
               repetition,
               i + 1,
               variableFieldStart,
               variableFieldCount,
               *variableFields);
      (*variableFields)--;
    }

    if (!field->camelName && !field->name)
    {
      logDebug("PGN %u has unknown bytes at end: %zu\n", pgn->pgn, length - (startBit >> 3));
      break;
    }

    // The copy is bounded: the longest generated J1939 field name is 83 bytes,
    // and with the repetition suffix a short buffer would overflow on the stack.
    if (showCamel)
    {
      snprintf(fieldName, sizeof(fieldName), "%s", field->camelName ? field->camelName : field->name);
    }
    else
    {
      snprintf(fieldName, sizeof(fieldName), "%s", field->name);
    }

    if (repetition >= 1 && !showJson)
    {
      // The separator follows the naming style in use ("windSpeed_2" vs
      // "Wind Speed 2"). This used to key on camelName presence as a cheap
      // proxy for the -camel mode, which broke down once every field
      // carries an explicit camelName (id) from the generated tables.
      size_t len = strlen(fieldName);
      snprintf(fieldName + len, sizeof(fieldName) - len, "%s%u", showCamel ? "_" : " ", repetition);
    }

    if (!printField(field, fieldName, data, length, startBit, &bits, true))
    {
      r = false;
      break;
    }

    startBit += bits;
  }

  g_fieldsEndBit = startBit;

  // A set the PGN defines is always written, as [] when the message has no bytes left for it.
  if (showJson && r)
  {
    if (pgn->repeatingCount1 > 0 && !listWritten[0])
    {
      printEmptyList("list", &listOpen);
    }
    if (pgn->repeatingCount2 > 0 && !listWritten[1])
    {
      printEmptyList("list2", &listOpen);
    }
  }

  return r;
}

/*
 * Variable fields only occur in PGN 126208, where they refer
 * to a field in a different PGN definition.
 *
 * The PGN that they refer to is already in g_refPrn,
 * but this may have to be refined for proprietary PGNs or PGNs with
 * other match fields.
 */
extern bool fieldPrintVariable(const Field   *variableField,
                               const char    *fieldName,
                               const uint8_t *data,
                               size_t         dataLen,
                               size_t         startBit,
                               size_t        *bits)
{
  bool r;
  bool usedCatchAll = false;

  if (g_refPrn != 0)
  {
    if (g_refPgn == NULL)
    {
      const uint8_t *variableFields = data + startBit / 8 - 2;
      size_t         variableLen    = data + dataLen - variableFields;
      g_refPgn                      = getMatchingPgnByParameters(g_refPrn, variableFields, variableLen);
    }
    if (g_refPgn == NULL)
    {
      /*
       * The parameters seen so far do not pick a single variant. That is the
       * normal case for a request against a proprietary PGN -- 126720 has
       * dozens of variants and a Manufacturer/Industry pair alone narrows
       * nothing -- and it used to fail the whole 126208 record, discarding the
       * parameters that were perfectly decodable.
       *
       * Borrow the catch-all definition instead. Parameter indices address the
       * leading fields, which the variants share (a proprietary PGN opens with
       * Manufacturer / Reserved / Industry whichever variant it turns out to
       * be), so the field this parameter names is the right one even though
       * the variant is still unknown.
       *
       * It has to be the catch-all, not merely the first definition: the first
       * definition of 126720 is somebody's specific variant whose Manufacturer
       * Code is a *match* field, so borrowing it makes every request from a
       * different manufacturer fail the match and skip the record.
       */
      g_refPgn   = searchForUnknownPgn(g_refPrn);
      usedCatchAll = true;
      logDebug("Field %s: PGN %d variant unresolved, using its catch-all definition\n", fieldName, g_refPrn);
    }
    if (g_refPgn != NULL)
    {
      int          field    = data[startBit / 8 - 1];
      const Field *refField = getParameterField(g_refPgn, field);

      if (refField != NULL)
      {
        /*
         * Only when we fell back to the catch-all: its trailing `Data` field
         * is variable-length with nothing to derive a width from, so take the
         * rest of the message as the value. For a request that is the useful
         * reading: "match records whose field starts with these bytes".
         *
         * This must not catch a variable-length field of a *resolved* PGN --
         * 126998's Configuration Information strings are size 0 too, and they
         * print perfectly well through the normal path.
         */
        if (usedCatchAll && refField->size == 0 && dataLen * 8 > startBit)
        {
          logDebug("Field %s: variable-length target '%s', emitting the remainder\n", fieldName, refField->name);
          *bits = dataLen * 8 - startBit;
          return fieldPrintBinary(variableField, fieldName, data, dataLen, startBit, bits);
        }

        logDebug("Field %s: found variable field %u '%s'\n", fieldName, g_refPrn, refField->name);
        // Name the target's field, so a reader need not look up the target PGN to know what the value is (#1157).
        if (showJson && refField->camelName != NULL)
        {
          mprintf("%s\"parameterId\":\"%s\"", getSep(), refField->camelName);
          sep = ",";
        }
        r     = printField(refField, fieldName, data, dataLen, startBit, bits, false);
        *bits = (*bits + 7) & ~0x07; // round to bytes
        return r;
      }
      logError("Field %s: PGN %d has no field # %d\n", fieldName, g_refPrn, field);
    }
  }

  logError("Field %s: cannot derive variable length for PGN %d field # %d\n", fieldName, g_refPrn, data[-1]);
  *bits = 8; /* Gotta assume something */
  return false;
}
