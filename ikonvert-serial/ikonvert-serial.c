/*
Read and write to a Digital Yacht iKonvert over its serial device.
This can be a serial version connected to an actual serial port
or an USB version connected to the virtual serial port.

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

#include <fcntl.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "common.h"
#include "ikonvert.h"
#include "license.h"
#include "parse.h"

#define SEND_ALL_INIT_MESSAGES (14)

static bool verbose;
static bool readonly;
static bool writeonly;
static bool passthru;
static bool rate_limit_off;
static long timeout;
static long resetTimeout;
static bool isFile;
static bool isSerialDevice;
static bool hexMode;
static int  sendInitState;
static int  sequentialStatusMessages;
static int  debugReset = -1;

int baudRate = B230400;
int speed    = 230400;

// Yeah globals. We're trying to avoid malloc()/free() to run quickly on limited memory hardware
StringBuffer writeBuffer; // What we still have to write to device
StringBuffer readBuffer;  // What we have already read from device
StringBuffer inBuffer;    // What we have already read from stdin but is not complete yet
StringBuffer dataBuffer;  // Temporary buffer during parse or generate
StringBuffer txList;      // TX list to send to iKonvert
StringBuffer rxList;      // RX list to send to iKonvert

uint64_t lastNow; // Epoch time of last timestamp

static void processInBuffer(StringBuffer *in, StringBuffer *out);
static bool processReadBuffer(StringBuffer *in, int out);
static void initializeDevice(void);
static void sendNextInitCommand(void);

/*
 * Parse the options, then relay between a Digital Yacht iKonvert and stdin/stdout:
 * received frames go out in canboat format, lines read in are sent to the bus.
 */
int main(int argc, char **argv)
{
  int            handle;
  struct termios attr;
  char          *name   = argv[0];
  char          *device = 0;
  struct stat    statbuf;
  int            ac = argc;
  char         **av = argv;

  setProgName(av[0]);
  while (ac > 1)
  {
    if (strcasecmp(av[1], "-version") == 0)
    {
      printf("%s\n", VERSION);
      exit(0);
    }
    else if (strcasecmp(av[1], "-w") == 0)
    {
      writeonly = true;
    }
    else if (strcasecmp(av[1], "-p") == 0)
    {
      passthru = true;
    }
    else if (strcasecmp(av[1], "-r") == 0)
    {
      readonly = true;
    }
    else if (strcasecmp(av[1], "-v") == 0)
    {
      verbose = true;
    }
    else if (strcasecmp(av[1], "-x") == 0)
    {
      hexMode = true;
    }
    else if (strcasecmp(av[1], "--rate-limit-off") == 0 || strcasecmp(argv[1], "-l") == 0)
    {
      rate_limit_off = true;
    }
    else if (strcasecmp(av[1], "-rx") == 0 && ac > 2)
    {
      ac--;
      av++;
      if (sbGetLength(&rxList) > 0)
      {
        sbAppendString(&rxList, ",");
      }
      sbAppendFormat(&rxList, "%s", av[1]);
    }
    else if (strcasecmp(av[1], "-tx") == 0 && ac > 2)
    {
      ac--;
      av++;
      if (sbGetLength(&txList) > 0)
      {
        sbAppendString(&txList, ",");
      }
      sbAppendFormat(&txList, "%s", av[1]);
    }
    else if (strcasecmp(av[1], "-t") == 0 && ac > 2)
    {
      ac--;
      av++;
      timeout = (long) parseNumberOption("-t", av[1], 0, INT32_MAX);
      logDebug("timeout set to %ld seconds\n", timeout);
    }
    else if (strcasecmp(av[1], "-reset") == 0 && ac > 2)
    {
      ac--;
      av++;
      resetTimeout = (long) parseNumberOption("-reset", av[1], 0, INT32_MAX);
      logDebug("reset timeout set to %ld seconds\n", resetTimeout);
    }
    else if (strcasecmp(av[1], "-s") == 0 && ac > 2)
    {
      ac--;
      av++;
      speed = (int) parseNumberOption("-s", av[1], 1, INT32_MAX);
      switch (speed)
      {
        case 38400:
          baudRate = B38400;
          break;
        case 57600:
          baudRate = B57600;
          break;
        case 115200:
          baudRate = B115200;
          break;
        case 230400:
          baudRate = B230400;
          break;
#ifdef B460800
        case 460800:
          baudRate = B460800;
          break;
#endif
#ifdef B921600
        case 921600:
          baudRate = B921600;
          break;
#endif
        default:
          device = 0;
          break;
      }
      logDebug("speed set to %d (%d) baud\n", speed, baudRate);
    }
    else if (strcasecmp(av[1], "-d") == 0)
    {
      setLogLevel(LOGLEVEL_DEBUG);
    }
    else if (!device)
    {
      device = av[1];
    }
    else
    {
      device = 0;
      break;
    }
    ac--;
    av++;
  }

  if (!device)
  {
    fprintf(stderr,
            "Usage: %s [-w] -[-p] [-r] [-v] [-d] [-s <n>] [-t <n>] device\n"
            "\n"
            "Options:\n"
            "  -w                    writeonly mode, data from device is not sent to stdout\n"
            "  -r                    readonly mode, data from stdin is not sent to device\n"
            "  -p                    passthru mode, data from stdin is also sent to stdout\n"
            "  -v                    verbose\n"
            "  -d                    debug\n"
            "  -rx <list>            Set PGN receive list\n"
            "  -tx <list>            Set PGN transmit list\n"
            "  -l | --rate-limit-off Disable TX rate limits (use at own risk)\n"
            "  -s <n>                set baudrate to 38400, 57600, 115200, 230400"
#ifdef B460800
            ", 460800"
#endif
#ifdef B921600
            ", 921600"
#endif
            " (default 230400)\n"
            "  -t <n>                timeout, if no message is received after <n> seconds the program quits\n"
            "  -x                    hex instead of base64 mode"
            "  <device> can be a serial device, a normal file containing a raw log,\n"
            "  or the address of a TCP server in the format tcp://<host>[:<port>]\n"
            "\n"
            "  Examples: %s /dev/ttyUSB0\n"
            "            %s tcp://192.168.1.1:10001\n"
            "\n" COPYRIGHT,
            name,
            name,
            name);
    exit(1);
  }

  logDebug("Opening %s\n", device);
  if (strncmp(device, "tcp:", STRSIZE("tcp:")) == 0)
  {
    handle = open_socket_stream(device);
    logDebug("socket = %d\n", handle);
    isFile = true;
    if (handle < 0)
    {
      logAbort("Cannot open TCP stream %s\n", device);
    }
  }
  else
  {
    handle = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    logDebug("fd = %d\n", handle);
    if (handle < 0)
    {
      logAbort("Cannot open device %s\n", device);
    }
    if (fstat(handle, &statbuf) < 0)
    {
      logAbort("Cannot determine device %s\n", device);
    }
    isFile = S_ISREG(statbuf.st_mode);
  }

  if (isFile)
  {
    logInfo("Device is a normal file, do not set the attributes.\n");
  }
  else
  {
    logDebug("Device is a serial port, set the attributes for %d baud.\n", speed);

    memset(&attr, 0, sizeof(attr));
    if (cfsetspeed(&attr, baudRate) < 0)
    {
      logAbort("Cannot set baudrate %d\n", speed);
    }

    attr.c_cflag |= CS8 | CLOCAL | CREAD;

    attr.c_iflag |= IGNPAR;
    attr.c_cc[VMIN]  = 1;
    attr.c_cc[VTIME] = 0;
    tcflush(handle, TCIFLUSH);
    tcsetattr(handle, TCSANOW, &attr);

    isSerialDevice = true;
    initializeDevice();
  }

  if (readonly)
  {
    // Defensive: pin fd 0 to /dev/null. The main loop already
    // skips STDIN_FILENO in readonly mode (see inHandle gate),
    // but this guards against any future code path that calls
    // read(0,..) and against the kernel handing fd 0 to a
    // subsequent open() if stdin were closed outright.
    int devnull = open("/dev/null", O_RDONLY);
    if (devnull >= 0)
    {
      dup2(devnull, STDIN_FILENO);
      close(devnull);
    }
  }

  fputs(CANBOAT_FORMAT_FAST_HEADER, stdout);
  emitCanboatStartupRecord("ikonvert-serial", device);

  for (;;)
  {
    uint8_t data[1024];
    ssize_t r;
    bool    receivedSomething = false;

    int writeHandle = (sbGetLength(&writeBuffer) > 0) ? handle : INVALID_SOCKET;
    // -r mode: never poll stdin. We mustn't transmit user
    // payloads to the bus and we don't want to drain stdin
    // bytes that may be intended for something else. The init
    // gate (sendInitState == 0) keeps stdin idle until the
    // device handshake is complete.
    int inHandle    = (!readonly && sendInitState == 0 && writeHandle == INVALID_SOCKET) ? STDIN : INVALID_SOCKET;

    int rd = isReady(handle, inHandle, writeHandle, timeout);

    logDebug("isReady(%d, %d, %d, %ld) = %d\n", handle, inHandle, writeHandle, timeout, rd);

    if ((rd & FD1_ReadReady) > 0)
    {
      r = read(handle, data, sizeof data);
      if (r > 0)
      {
        sbAppendData(&readBuffer, data, r);
      }
      if (r < 0)
      {
        logAbort("Error reading device: %s\n", strerror(errno));
      }
      if (r == 0)
      {
        logAbort("EOF on device\n");
      }
    }

    if ((rd & FD2_ReadReady) > 0)
    {
      r = read(STDIN, data, sizeof data);
      if (r > 0)
      {
        sbAppendData(&inBuffer, data, r);
        processInBuffer(&inBuffer, &writeBuffer);
      }
      if (r < 0)
      {
        logAbort("Error reading stdin: %s\n", strerror(errno));
      }
      if (r == 0)
      {
        logAbort("EOF on stdin\n");
      }
    }

    if ((rd & FD3_WriteReady) > 0 && sbGetLength(&writeBuffer) > 0)
    {
      r = write(handle, sbGet(&writeBuffer), sbGetLength(&writeBuffer));
      if (r > 0)
      {
        if (verbose)
        {
          logInfo("Sent [%-1.*s]\n", (int) r, sbGet(&writeBuffer));
        }
        sbDelete(&writeBuffer, 0, (size_t) r); // Eliminate written bytes from buffer
      }
      if (r == 0)
      {
        logAbort("EOF on stdout\n");
      }
    }

    if (sbGetLength(&readBuffer) > 0)
    {
      logDebug("readBuffer len=%zu\n", sbGetLength(&readBuffer));
      receivedSomething = processReadBuffer(&readBuffer, STDOUT);
    }

    // The isReady() function already aborted the program
    // where nothing at all was received from the iKonvert, for instance
    // when there is no N2K bus power.
    // However, we may also want reinitialize when there was no actual data
    // received from the iKonvert, e.g. no PGN was received. A reset of the
    // iKonvert is enough for that, so initializeDevices() suffices.
    if (sendInitState == 0 && resetTimeout > 0)
    {
      uint64_t now = getNow();

      if (debugReset > 0)
      {
        debugReset--;
      }

      if (lastNow == 0 || receivedSomething)
      {
        lastNow = now;
      }
      if (lastNow < now - 1000 * resetTimeout || debugReset == 0)
      {
        close(handle);
        logError("Last received N2K data %" PRIu64 " ms ago.\n", now - lastNow);
        logError("Restart process to reset device\n");
        execvp(argv[0], argv);
      }
    }
  }

  close(handle);
  return 0;
}

/* Received data from stdin. Once it is a full command parse it as FORMAT_FAST then convert to
 * format desired by device.
 */
static void processInBuffer(StringBuffer *in, StringBuffer *out)
{
  RawMessage msg;
  char      *p;

  while ((p = strchr(sbGet(in), '\n')) != 0)
  {
    if (!readonly && parseFastFormat(in, &msg) && msg.pgn < CANBOAT_PGN_START)
    {
      if (msg.len > FASTPACKET_MAX_SIZE)
      {
        // Only reassembly, not transmission, of ISO TP messages is implemented
        logError("PGN %u length %u exceeds fast packet maximum %u\n", msg.pgn, msg.len, FASTPACKET_MAX_SIZE);
      }
      else
      {
        // Format msg as iKonvert message
        sbAppendFormat(out, TX_PGN_MSG_PREFIX, msg.pgn, msg.dst);
        if (hexMode)
        {
          sbAppendEncodeHex(out, msg.data, msg.len, 0);
        }
        else
        {
          sbAppendEncodeBase64(out, msg.data, msg.len, 0);
        }
        sbAppendFormat(out, "\r\n");
        logDebug("SendBuffer [%s]\n", sbGet(out));
      }
    }
    else if (!readonly && msg.len > sizeof("$PDGY") && memcmp(msg.data, "$PDGY", sizeof("$PDGY")) == 0)
    {
      sbAppendData(out, msg.data, msg.len);
      sbAppendFormat(out, "\r\n");
      logDebug("SendBuffer [%s]\n", sbGet(out));
    }

    if (passthru)
    {
      ssize_t r = write(STDOUT, sbGet(in), p + 1 - sbGet(in));

      if (r <= 0)
      {
        logAbort("Cannot write to output\n");
      }
    }
    sbDelete(in, 0, p + 1 - sbGet(in));
  }

  if (!p)
  {
    if (sbGetLength(in) > sizeof("2019-01-20T14:42:04.636Z,0,129540,") + 3 * FASTPACKET_MAX_SIZE)
    {
      sbEmpty(in);
    }
    return;
  }
}

/**
 * We used to trust the iKonvert timestamp, but it has been observed that its clock can be quite
 * fast, e.g. the results are unreliable, so its much better to use the local clock.
 */
static void computeIKonvertTime(RawMessage *msg)
{
  fmtTimestamp(msg->timestamp, UINT64_C(0));
}

static bool parseIKonvertFormat(StringBuffer *in, RawMessage *msg)
{
  char        *end = sbGet(in) + strlen(sbGet(in)); // not sbGetLength as 'in' has been truncated
  char        *p   = sbGet(in);
  int          r;
  unsigned int pgn;
  unsigned int prio;
  unsigned int src;
  unsigned int dst;
  unsigned int t1;
  unsigned int t2;
  int          i;

  r = sscanf(p, RX_PGN_MSG_PREFIX "%n", &pgn, &prio, &src, &dst, &t1, &t2, &i);
  if (r != 6)
  {
    return false;
  }

  msg->prio = prio;
  msg->pgn  = pgn;
  msg->src  = src;
  msg->dst  = dst;

  p += i;
  if (hexMode)
  {
    sbAppendDecodeHex(&dataBuffer, p, end - p);
  }
  else
  {
    sbAppendDecodeBase64(&dataBuffer, p, end - p, BASE64_RFC);
  }
  msg->len = CB_MIN(sbGetLength(&dataBuffer), FASTPACKET_MAX_SIZE);
  memcpy(msg->data, sbGet(&dataBuffer), msg->len);
  sbEmpty(&dataBuffer);
  computeIKonvertTime(msg);
  return true;
}

static void initializeDevice(void)
{
  if (isSerialDevice)
  {
    sendInitState = SEND_ALL_INIT_MESSAGES;
    sendNextInitCommand();
  }
  else
  {
    sendInitState = 0;
  }
}

static void sendNextInitCommand(void)
{
  logDebug("sendNextInitCommand state=%d serial=%d\n", sendInitState, isSerialDevice);
  if (sendInitState > 0)
  {
    switch (sendInitState)
    {
      case 14:
        logInfo("iKonvert initialization start\n");
        sbAppendFormat(&writeBuffer, "%s\r\n", TX_OFFLINE_MSG);
        break;

      case 12:
        // Always issue N2NET_RESET so any RX/TX filter the device may
        // have stored in NVRAM from a previous session is wiped before
        // we (optionally) set our own. Adds one extra ACK round-trip
        // to every startup, but keeps the post-init filter state
        // predictable.
        sbAppendFormat(&writeBuffer, "%s\r\n", TX_RESET_MSG);
        break;

      case 10:
        if (sbGetLength(&rxList) > 0)
        {
          logInfo("iKonvert send RX list %s\n", sbGet(&rxList));
          sbAppendFormat(&writeBuffer, "%s,%s\r\n", TX_SET_RX_LIST_MSG, sbGet(&rxList));
          break;
        }
        sendInitState = 8;
        // and fallthru

      case 8:
        if (sbGetLength(&txList) > 0)
        {
          logInfo("iKonvert send TX list %s\n", sbGet(&txList));
          sbAppendFormat(&writeBuffer, "%s,%s\r\n", TX_SET_TX_LIST_MSG, sbGet(&txList));
          break;
        }
        sendInitState = 6;
        // and fallthru

      case 6:
        if (verbose || isLogLevelEnabled(LOG_DEBUG))
        {
          sbAppendFormat(&writeBuffer, "%s\r\n", TX_SHOWLISTS_MSG);
          break;
        }
        sendInitState = 4;
        // and fallthru

      case 4:
        sbAppendFormat(&writeBuffer, TX_ONLINE_MSG "\r\n", sbGetLength(&rxList) > 0 ? "NORMAL" : "ALL");
        break;

      case 2:
        if (rate_limit_off)
        {
          sbAppendFormat(&writeBuffer, "%s\r\n", TX_LIMIT_OFF);
          // Note: this has no confirmation, so reset init and set initstate to 0
        }
        sendInitState = 0;
        return;

      default:
        logInfo("Waiting for ack value %d\n", sendInitState);
        return;
    }
    sendInitState--;
  }
}

static bool parseIKonvertAsciiMessage(const char *msg, RawMessage *n2k)
{
  int error;
  int pgn;

  if (!parseConst(&msg, IKONVERT_ASCII_PREFIX))
  {
    return false;
  }

  if (parseConst(&msg, RX_TEXT_MSG))
  {
    logInfo("Connected to %s\n", msg);
    if (sendInitState == 13)
    {
      sendInitState--;
      logDebug("iKonvert initialization next phase %d\n", sendInitState);
    }
    return true;
  }
  if (sendInitState == 13)
  {
    sendInitState++;
    // Send message again on next loop
    return true;
  }

  if (parseConst(&msg, RX_SHOW_RX_LIST_MSG))
  {
    if (verbose)
    {
      logInfo("iKonvert will receive PGNs %s\n", msg);
    }
    return true;
  }

  if (parseConst(&msg, RX_SHOW_TX_LIST_MSG))
  {
    if (verbose)
    {
      logInfo("iKonvert will transmit PGNs %s\n", msg);
    }
    if (sendInitState == 5)
    {
      sendInitState--;
      logDebug("iKonvert initialization next phase %d\n", sendInitState);
    }
    return true;
  }

  if (parseConst(&msg, RX_ACK_MSG))
  {
    if (verbose)
    {
      logInfo("iKonvert acknowledge of %s\n", msg);
    }
    if ((sendInitState > 0) && (sendInitState % 2 == 1))
    {
      sendInitState--;
      logDebug("iKonvert initialization next phase %d\n", sendInitState);
    }
    return true;
  }

  if (parseConst(&msg, RX_NAK_MSG))
  {
    if (parseInt(&msg, &error, -1) && verbose)
    {
      logInfo("iKonvert NAK %d: %s\n", error, msg);
    }
    return true;
  }
  if (parseInt(&msg, &pgn, -1) && pgn == 0)
  {
    if (strcmp(msg, ",,,,,") == 0)
    {
      logDebug("iKonvert keep-alive seen\n");
      sequentialStatusMessages++;
      if (sequentialStatusMessages > 10)
      {
        initializeDevice();
      }
      return true;
    }

    n2k->pgn  = IKONVERT_BEM;
    n2k->prio = 7;
    n2k->src  = 0;
    n2k->dst  = 255;
    fmtTimestamp(n2k->timestamp, UINT64_C(0));

    int load, errors, count, uptime, addr, rejected;

    n2k->len = 15;
    memset(n2k->data, 0xff, n2k->len);

    if (parseInt(&msg, &load, 0xff))
    {
      n2k->data[0] = (uint8_t) load;
      if (verbose)
      {
        logInfo("CAN Bus load %d%%\n", load);
      }
    }
    if (parseInt(&msg, &errors, -1))
    {
      n2k->data[1] = (uint8_t) (errors >> 0);
      n2k->data[2] = (uint8_t) (errors >> 8);
      n2k->data[3] = (uint8_t) (errors >> 16);
      n2k->data[4] = (uint8_t) (errors >> 24);
      if (verbose)
      {
        logInfo("CAN Bus errors %d\n", errors);
      }
    }
    if (parseInt(&msg, &count, 0) && count != 0)
    {
      n2k->data[5] = (uint8_t) count;
      if (verbose)
      {
        logInfo("CAN device count %d\n", count);
      }
    }
    if (parseInt(&msg, &uptime, 0) && uptime != 0)
    {
      n2k->data[6] = (uint8_t) (uptime >> 0);
      n2k->data[7] = (uint8_t) (uptime >> 8);
      n2k->data[8] = (uint8_t) (uptime >> 16);
      n2k->data[9] = (uint8_t) (uptime >> 24);
      if (verbose)
      {
        logInfo("iKonvert uptime %ds\n", uptime);
      }
    }
    if (parseInt(&msg, &addr, 0) && addr != 0)
    {
      n2k->data[10] = (uint8_t) addr;
      // Source = the gateway's claimed CAN address. Lets downstream
      // tools attribute the network-status PGN to the iKonvert
      // itself instead of bucketing every gateway's status into
      // src=0.
      n2k->src = (uint8_t) addr;
      if (verbose)
      {
        logInfo("iKonvert address %d\n", addr);
      }
    }
    if (parseInt(&msg, &rejected, 0) && rejected != 0)
    {
      n2k->data[11] = (uint8_t) (rejected >> 0);
      n2k->data[12] = (uint8_t) (rejected >> 8);
      n2k->data[13] = (uint8_t) (rejected >> 16);
      n2k->data[14] = (uint8_t) (rejected >> 24);
      if (verbose)
      {
        logInfo("iKonvert rejected %d TX message requests\n", rejected);
      }
    }

    return true;
  }
  logError("Unknown iKonvert message: %s\n", msg);
  if (sendInitState > 0)
  {
    initializeDevice();
  }

  return false;
}

static bool processReadBuffer(StringBuffer *in, int out)
{
  RawMessage  msg;
  char       *p;
  const char *w;
  bool        allowInit = true;
  bool        ret       = false;

  logDebug("processReadBuffer len=%zu\n", sbGetLength(in));
  while ((p = sbSearchChar(in, '\n')) != 0)
  {
    w = sbGet(in);
    if ((p - w > sizeof IKONVERT_ASCII_PREFIX) && (w[0] == '$' || w[0] == '!'))
    {
      logDebug("processReadBuffer found record len=%zu\n", p - w);
      memset(&msg, 0, sizeof msg);

      p[0] = 0;

      if (p > w + 1 && p[-1] == '\r')
      {
        p[-1] = 0;
      }

      logDebug("Received [%s]\n", w);

      // ASCII control messages (TEXT, ACK, NAK, SHOW_*) drive
      // the init state machine. Parse them unconditionally —
      // including in -w mode — so the device handshake can
      // complete and we ever leave N2NET_OFFLINE.
      if (parseIKonvertAsciiMessage(sbGet(in), &msg))
      {
        logDebug("ASCII message [%s] handled\n", sbGet(in));
        if (allowInit)
        {
          sendNextInitCommand();
          allowInit = false;
        }
      }
      else if (parseIKonvertFormat(in, &msg))
      {
        sequentialStatusMessages = 0;
        if (sendInitState > 0)
        {
          msg.len = 0;
        }
        ret = true; // Got some actual N2K message from iKonvert, meaning it is still working so return true.
        if (writeonly)
        {
          // -w: drain & decode N2K data for liveness, but
          // don't pass it through to stdout.
          msg.len = 0;
        }
      }
      else
      {
        logError("Ignoring unknown or invalid message '%s'\n", sbGet(in));
      }

      if (msg.len > 0)
      {
        ssize_t r;

        // Format msg as FAST message
        sbAppendFormat(&dataBuffer, "%s,%u,%u,%u,%u,%u,", msg.timestamp, msg.prio, msg.pgn, msg.src, msg.dst, msg.len);
        sbAppendEncodeHex(&dataBuffer, msg.data, msg.len, ',');
        sbAppendString(&dataBuffer, "\n");

        r = write(out, sbGet(&dataBuffer), sbGetLength(&dataBuffer));
        if (r <= 0)
        {
          logAbort("Cannot write to output\n");
        }

        sbEmpty(&dataBuffer);
      }
    }
    else
    {
      logDebug("Junk record len=%zu\n", p + 1 - sbGet(in));
    }
    sbDelete(in, 0, p + 1 - sbGet(in));
  }
  if (sbGetLength(in) > 0 && *sbGet(in) != '$' && *sbGet(in) != '!')
  {
    // Remove any gibberish from buffer
    sbEmpty(in);
  }

  return ret;
}
