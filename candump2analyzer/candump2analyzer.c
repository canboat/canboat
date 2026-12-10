/*

Convert can-utils/candump output format to the analyzer's RAWFORMAT_PLAIN input format.

Many Linux distributions now implement SocketCAN support and further include
the can-utils for monitoring and exercising CAN bus interfaces.

Further info re: SocketCAN and the can-utils can be viewed here...

http://en.wikipedia.org/wiki/SocketCAN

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
#include <stdio.h>
#include <time.h>

#include "common.h"

#define MSG_BUF_SIZE 2000
#define CANDUMP_DATA_INC_3 3
#define CANDUMP_DATA_INC_2 2
#define MAX_DATA_BYTES 223

// There are at least three variations in candump output
// format which are currently handled...
//
#define FMT_TBD 0
#define FMT_1 1 // Angstrom ex:	"<0x18eeff01> [8] 05 a0 be 1c 00 a0 a0 c0"
#define FMT_2 2 // Debian ex:	"   can0  09F8027F   [8]  00 FC FF FF 00 00 FF FF"
#define FMT_3 3 // candump log ex:	"(1502979132.106111) slcan0 09F50374#000A00FFFF00FFFF"
#define FMT_4 4 // tshark of pcap:10131  29.555750              ?              CAN 16 XTD: 0x09fd0223   00 49 02 1c a7 fa ff ff
#define FMT_5 5 // Navico port 8086: 0021200 0e 1d ff 9d 08 00 00 00 80 df 3f 9f 34 12 ff 0d
#define FMT_6 6 // PCAN-View v1.1: "     1)         2.7  Rx     09F11324  8  53 84 9E 01 00 FF FF FF"
#define FMT_7 7 // candump -t: " (1502979132.106111)  can0  09F8027F   [8]  00 FC FF FF 00 00 FF FF"

// Milliseconds from the digits after the dot in `frac` ("123456" -> 123,
// "1" -> 100): from the text, not a double, so .100000 never becomes .099.
static int fractionMillis(const char *frac)
{
  int ms = 0;
  int i;

  for (i = 0; i < 3; i++)
  {
    ms = ms * 10 + ((frac != NULL && isdigit((unsigned char) frac[0])) ? *frac++ - '0' : 0);
  }
  return ms;
}

// Seconds as candump -ta, -td and -tz print them: digits, optionally a dot and more digits.
static bool isSeconds(const char *ts)
{
  size_t whole = strspn(ts, "0123456789");

  if (whole == 0)
  {
    return false;
  }
  if (ts[whole] == 0)
  {
    return true;
  }
  return ts[whole] == '.' && strspn(ts + whole + 1, "0123456789") > 0 && ts[whole + 1 + strspn(ts + whole + 1, "0123456789")] == 0;
}

// A date and time as candump -tA prints it: "2015-07-10 08:17:33", optionally a dot and digits.
static bool isDateTime(const char *ts)
{
  static const char shape[] = "dddd-dd-dd dd:dd:dd";
  size_t            i;

  for (i = 0; i < sizeof(shape) - 1; i++)
  {
    if (shape[i] == 'd' ? !isdigit((unsigned char) ts[i]) : ts[i] != shape[i])
    {
      return false;
    }
  }
  if (ts[i] == 0)
  {
    return true;
  }
  return ts[i] == '.' && strspn(ts + i + 1, "0123456789") > 0 && ts[i + 1 + strspn(ts + i + 1, "0123456789")] == 0;
}

// The pretty (Debian) line after the timestamp `candump -t` puts in front of
// it: epoch seconds (-ta), a local date and time (-tA, "2017-08-17 15:12:12.106111")
// or seconds since the previous or first frame (-td, -tz). Writes the time as
// the analyzer's PLAIN timestamp: epoch seconds in UTC, the local date and time
// in UTC by this host's zone (TZ), and the relative seconds as a time of day,
// which has no date.
// Returns false when the line is not of this form. Only the frame token says
// whether it is the -l log form (`<canid>#<bytes>`): candump -a's ASCII column
// may hold a '#'.
static bool parseTimedPretty(const char *p, char *timestamp, size_t timestampSize, unsigned int *canid, int *size)
{
  char        ts[40];
  char        frame[32];
  const char *frac;
  int         end = 0;

  if (sscanf(p, " (%39[^)]) %*s %31s", ts, frame) != 2 || strchr(frame, '#') != NULL
      || sscanf(p, " (%*[^)]) %*s %x [%d] %n", canid, size, &end) != 2 || end == 0)
  {
    return false;
  }
  frac = strchr(ts, '.');
  if (isDateTime(ts))
  {
    // candump -tA prints the capturing host's localtime(); read it as local
    // time in this host's zone (TZ) and write UTC, as every other timestamp is.
    struct tm  local = {0};
    struct tm *utc;
    time_t     localEpoch; // not `unix`: GCC predefines that as 1
    char       hms[24];

    sscanf(ts, "%d-%d-%d %d:%d:%d", &local.tm_year, &local.tm_mon, &local.tm_mday, &local.tm_hour, &local.tm_min, &local.tm_sec);
    local.tm_year -= 1900;
    local.tm_mon -= 1;
    local.tm_isdst = -1;
    localEpoch     = mktime(&local);
    utc            = (localEpoch == (time_t) -1) ? NULL : gmtime(&localEpoch);
    if (utc == NULL)
    {
      return false;
    }
    strftime(hms, sizeof(hms), "%F-%T", utc);
    snprintf(timestamp, timestampSize, "%s.%03d", hms, fractionMillis(frac ? frac + 1 : NULL));
    return true;
  }
  if (!isSeconds(ts))
  {
    return false;
  }
  {
    time_t     whole = (time_t) strtoll(ts, NULL, 10);
    struct tm *utc   = gmtime(&whole);
    bool       epoch = strcspn(ts, ".") >= 9; // epoch seconds have nine or ten digits
    char       hms[24];

    if (utc == NULL)
    {
      return false;
    }
    strftime(hms, sizeof(hms), epoch ? "%F-%T" : "%T", utc);
    snprintf(timestamp, timestampSize, "%s.%03d", hms, fractionMillis(frac ? frac + 1 : NULL));
  }
  return true;
}

// PCAN-View per-message timestamps are relative offsets in ms; the
// ;$STARTTIME= header gives the absolute start as an OLE Automation date
// (days since 1899-12-30). 25569 is the day count from that epoch to the Unix
// epoch (1970-01-01).
#define OLE_EPOCH_TO_UNIX_DAYS 25569.0

// The Angstrom and Debian styles declare the frame length in [n] and then list
// the bytes. A classic CAN frame has at most 8, and the line must hold exactly
// n bytes: one cut short must not be padded from whatever the data loop below
// reads past its end, and surplus bytes must not be dropped. Only the quoted
// ASCII column that `candump -a` prints may follow them. The Rust candump
// reader applies the same rules.
static bool bracketPayloadComplete(const char *line, int size)
{
  const char *p = strchr(line, ']');
  int         n = 0;

  if (size < 0 || size > 8 || p == NULL)
  {
    return false;
  }
  for (p++; *p != 0;)
  {
    while (isspace((unsigned char) *p))
    {
      p++;
    }
    if (*p == 0)
    {
      break;
    }
    if (!isxdigit((unsigned char) p[0]) || !isxdigit((unsigned char) p[1]) || !(p[2] == 0 || isspace((unsigned char) p[2])))
    {
      return n == size && *p == '\'';
    }
    if (++n > size)
    {
      return false;
    }
    p += 2;
  }
  return n == size;
}

void gettimeval(struct timeval *tv, double sec)
{
  tv->tv_sec  = sec;
  tv->tv_usec = (sec - tv->tv_sec) * 1000000;
}

int main(int argc, char **argv)
{
  char  msg[MSG_BUF_SIZE];
  FILE *infile  = stdin;
  FILE *outfile = stdout;

  if (argc > 1)
  {
    if (strcasecmp(argv[1], "-version") == 0)
    {
      printf("%s\n", VERSION);
      exit(0);
    }
    infile = fopen(argv[1], "r");
    if (!infile)
    {
      fprintf(stderr, "Could not open input file '%s' (%s)\n", argv[1], strerror(errno));
      return 1;
    }
  }

  // For every line in the candump file...
  //
  int          format           = FMT_TBD;
  unsigned int candump_data_inc = CANDUMP_DATA_INC_3;
  double       pcanStartTime    = 0.0; // FMT_6: Unix epoch seconds parsed from ;$STARTTIME=

  msg[sizeof(msg) - 1] = '\0'; // Make sure algorithm ends
  while (fgets(msg, sizeof(msg) - 1, infile))
  {
    char *p = msg;

    // Ignore empty and comment lines within the candump input.
    //
    while (isspace(*p))
    {
      p++;
    }

    // PCAN-View carries a ;$STARTTIME=<OLE date> header. Capture it so the
    // relative per-message offsets can be turned into absolute timestamps.
    if (strncmp(p, ";$STARTTIME=", STRSIZE(";$STARTTIME=")) == 0)
    {
      double ole;
      if (sscanf(p + STRSIZE(";$STARTTIME="), "%lf", &ole) == 1)
      {
        pcanStartTime = (ole - OLE_EPOCH_TO_UNIX_DAYS) * 86400.0;
      }
      continue;
    }

    // Comment lines: '#' for most formats, ';' for PCAN-View.
    if (*p == 0 || *p == '\r' || *p == '\n' || *p == '#' || *p == ';')
    {
      continue;
    }

    // Remove whitespace (including CR, LF) at end
    char *e = p + strlen(msg) - 1;
    while (e >= p && isspace(*e))
    {
      e--;
    }
    e[1] = '\0';

    // Process the CAN ID
    //
    uint32_t canid          = 0;
    int      size           = 0;
    double   currentTime    = 0.;
    uint32_t currentTimeInt = 0;
    uint8_t *u              = (uint8_t *) &canid;
    char     pcanType[8]    = {0};  // FMT_6: "Rx" / "Tx"
    int      pcanDataOff    = 0;    // FMT_6: offset within the line of the data bytes
    char    *pcanData       = NULL; // FMT_6: pointer to the data bytes
    char     timedStamp[48];        // FMT_7: the timestamp as written

    // Determine which candump format is being used.
    //
    if (format == FMT_TBD)
    {
      // Format not yet detected.
      // See if we can match one.
      //
      if (sscanf(p, "<%x> [%d] ", &canid, &size) == 2)
      {
        format = FMT_1;
      }
      else if (parseTimedPretty(p, timedStamp, sizeof(timedStamp), &canid, &size))
      {
        format = FMT_7;
      }
      else if (sscanf(p, " %*s %x [%d] ", &canid, &size) == 2)
      {
        format = FMT_2;
      }
      else if (sscanf(p, "(%lf) %*s %8x#", &currentTime, &canid) == 2)
      {
        format           = FMT_3;
        candump_data_inc = CANDUMP_DATA_INC_2;
        size             = (strlen(strchr(p, '#')) - 1) / 2;
      }
      else if (strstr(p, "CAN 16 XTD:") != NULL)
      {
        format = FMT_4;
      }
      else if (sscanf(p, "%07x %02hhx %02hhx %02hhx %02hhx %02x", &currentTimeInt, u, u + 1, u + 2, u + 3, &size) == 6)
      {
        format = FMT_5;
      }
      else if (sscanf(p, "%*u)%lf %7s %x %u%n", &currentTime, pcanType, &canid, &size, &pcanDataOff) == 4
               && (pcanType[0] == 'R' || pcanType[0] == 'T'))
      {
        format      = FMT_6;
        currentTime = pcanStartTime + currentTime / 1000.0; // ms offset -> absolute seconds
        pcanData    = p + pcanDataOff;
      }
      else
      {
        continue;
      }
    }
    else if (format == FMT_1)
    {
      if (sscanf(p, "<%x> [%d] ", &canid, &size) != 2)
      {
        continue;
      }
    }
    else if (format == FMT_2)
    {
      if (sscanf(p, " %*s %x [%d] ", &canid, &size) != 2)
      {
        continue;
      }
    }
    else if (format == FMT_7)
    {
      if (!parseTimedPretty(p, timedStamp, sizeof(timedStamp), &canid, &size))
      {
        continue;
      }
    }
    else if (format == FMT_3)
    {
      if (sscanf(p, "(%lf) %*s %8x#", &currentTime, &canid) != 2)
      {
        continue;
      }
      size = (strlen(strchr(p, '#')) - 1) / 2;
    }
    else if (format == FMT_4)
    {
      if (sscanf(p, "%*d %lf %*s CAN %d XTD: 0x%8x   ", &currentTime, &size, &canid) != 3)
      {
        continue;
      }
      size = size - 8;
    }
    else if (format == FMT_5)
    {
      if (sscanf(p, "%07x %02hhx %02hhx %02hhx %02hhx %02x", &currentTimeInt, u, u + 1, u + 2, u + 3, &size) != 6)
      {
        continue;
      }
    }
    else if (format == FMT_6)
    {
      if (sscanf(p, "%*u)%lf %7s %x %u%n", &currentTime, pcanType, &canid, &size, &pcanDataOff) != 4
          || (pcanType[0] != 'R' && pcanType[0] != 'T'))
      {
        continue;
      }
      currentTime = pcanStartTime + currentTime / 1000.0; // ms offset -> absolute seconds
      pcanData    = p + pcanDataOff;
    }

    // The SocketCAN candump styles keep CAN_ERR_FLAG (0x20000000) on an error
    // frame (candump -e, and pcap2candump.py from a capture made with error
    // reporting). It holds controller state, not NMEA 2000 data, and the Rust
    // readers skip it too. Other formats use the bits above 28 differently.
    // Before the payload check: pretty candump -e appends "ERRORFRAME" after
    // the bytes, which is not a malformed line.
    if ((format == FMT_1 || format == FMT_2 || format == FMT_3 || format == FMT_7) && (canid & 0x20000000) != 0)
    {
      continue;
    }

    if ((format == FMT_1 || format == FMT_2 || format == FMT_7) && !bracketPayloadComplete(p, size))
    {
      fprintf(stderr,
              "Skipping candump line: its bytes do not match its [%d], or that is more than 8: %.*s\n",
              size,
              (int) strcspn(p, "\r\n"),
              p);
      continue;
    }

    // NMEA 2000 always uses 29-bit extended CAN identifiers. CAN 1.0 / 2.0A
    // standard frames use an 11-bit identifier (max 0x7ff) and cannot be NMEA
    // 2000, so the analyzer can't decode them -- skip them.
    if (canid <= 0x7ff)
    {
      continue;
    }

    unsigned int pri = 0;
    unsigned int src = 0;
    unsigned int dst = 255;
    unsigned int pgn = 0;

    getISO11783BitsFromCanId(canid, &pri, &pgn, &src, &dst);

    int            msec;
    char           timestamp[20];
    struct timeval tv;
    struct tm     *utc;

    // If the candump format includes a usec timestamp, convert
    // that to a timeval, otherwise use gettimeofday.
    //
    if (format >= FMT_3)
    {
      gettimeval(&tv, currentTime);
    }
    else
    {
      gettimeofday(&tv, NULL);
    }

    // strftime doesn't support fractional seconds, so use another
    // variable.
    //
    msec = lrint(tv.tv_usec / 1000.0);
    if (msec >= 1000)
    {
      msec -= 1000;
      tv.tv_sec++;
    }

    utc = gmtime(&tv.tv_sec);

    // %F = YYYY-MM-DD
    // %T = HH:MM:SS
    //
    strftime(timestamp, 20, "%F-%T", utc);

    // Output all but the data bytes.
    //
    if (format == FMT_7)
    {
      fprintf(outfile, "%s,%d,%d,%d,%d,%d", timedStamp, pri, pgn, src, dst, size);
    }
    else
    {
      fprintf(outfile, "%s.%03d,%d,%d,%d,%d,%d", timestamp, msec, pri, pgn, src, dst, size);
    }

    // Now process the data bytes.
    //
    int          i;
    char         separator;
    unsigned int data;

    if (format == FMT_5)
    {
      p = strstr(p, " ");
      p += sizeof("0e 1d ff 9d 08 00 00 00");
      separator = ' ';
    }
    else if (format == FMT_6)
    {
      // pcanData points at the whitespace preceding the first data byte.
      p         = pcanData;
      separator = ' ';
    }
    else if (format == FMT_4)
    {
      p         = strstr(p, "XTD: ") + sizeof("XTD: ");
      separator = ' ';
      for (; p < msg + sizeof(msg) && *p != 0 && *p != separator; ++p)
        ;
    }
    else
    {
      separator = (format == FMT_3) ? '#' : ']';
      for (p = msg; p < msg + sizeof(msg) && *p != 0 && *p != separator; ++p)
        ;
    }
    if (*p == separator)
    {
      if (format == FMT_3)
      {
        p++;
      }
      else
      {
        while (*(++p) == ' ')
          ;
      }
      if (format == FMT_1 || format == FMT_2 || format == FMT_7)
      {
        // Walk the bytes as bracketPayloadComplete() counted them: any
        // whitespace between them, not a fixed stride.
        for (i = 0; i < size; i++, p += 2)
        {
          while (isspace((unsigned char) *p))
          {
            p++;
          }
          sscanf(p, "%2x", &data);
          fprintf(outfile, ",%02x", data);
        }
      }
      else
      {
        for (i = 0; i < size; i++, p += candump_data_inc)
        {
          sscanf(p, "%2x", &data);
          fprintf(outfile, ",%02x", data);
        }
      }
    }
    fprintf(outfile, "\n");
    fflush(outfile);
  }
}
