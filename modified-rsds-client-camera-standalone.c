/*
 *****************************************************************************
 *  CarMaker - Version 14.1.1
 *  Virtual Test Driving Tool
 *
 *  Raw Signal Data Stream example client for IPGMovie 8.0 or later versions,
 *  including Movie NX.
 *
 *  Modified for dataset recording:
 *  - creates a unique run folder per client start: ./dataset/run_YYYYmmdd_HHMMSS
 *  - creates per-camera folders: .../cam00, cam01, ...
 *  - saves RGB as PPM with a per-camera frame counter (no overwrites)
 *
 *  Usage (Windows):
 *    rsds-client-camera-standalone.exe -p 2210 -s ppm
 *    rsds-client-camera-standalone.exe -p 2210 -s ppm -o ./dataset
 *    rsds-client-camera-standalone.exe -p 2210 -s ppm -o D:/Datasets/MyProject
 *
 *  Compiling:
 *    Linux:
 *      gcc -Wall -Os -o rsds-client-camera-standalone rsds-client-camera-standalone.c
 *    MS Windows (MSYS/MinGW):
 *      gcc -Wall -Os -o rsds-client-camera-standalone.exe rsds-client-camera-standalone.c -lws2_32
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <sys/time.h>
#include <signal.h>
#include <inttypes.h>
#include <time.h>

#ifdef WIN32
# include <winsock2.h>
# include <direct.h>   // _mkdir
# define mkdir(path, mode) _mkdir(path)
#else
# include <sys/socket.h>
# include <sys/types.h>
# include <net/if.h>
# include <netinet/in.h>
# include <arpa/inet.h>
# include <netdb.h>
# include <unistd.h>
# include <sys/stat.h>
#endif

typedef enum {
    SaveFormat_DataNotSaved = 0,
    SaveFormat_Raw,
    SaveFormat_PPM,
    SaveFormat_PGM_byte,
    SaveFormat_PGM_short,
    SaveFormat_PGM_float,
} tSaveFormat;

static struct {
    FILE       *EmbeddedDataCollectionFile;
    char       *MovieHost;                 // pc on which IPGMovie or Movie NX runs
    int         MoviePort;                 // TCP/IP port for RSDS
    int         sock;                      // TCP/IP Socket
    char        sbuf[64];                  // Buffer for transmitted information
    int         RecvFlags;                 // Receive Flags
    int         Verbose;                   // Logging Output
    int         ConnectionTries;
    tSaveFormat SaveFormat;
    int         TerminationRequested;

    // dataset output
    char        OutputRoot[256];           // base output folder (default ./dataset)
    char        RunDir[512];               // full run folder path (auto-created)
} RSDScfg;

static struct {
    double                 tFirstDataTime;
    double                 tStartSim;
    double                 tEndSim;
    double                 tLastSimTime;
    unsigned long long int nBytesTotal;
    unsigned long long int nBytesSim;
    unsigned long int      nImagesTotal;
    unsigned long int      nImagesSim;
    unsigned char          nChannels;
} RSDSIF;

static unsigned long gFrameCount[256] = {0};

static void RSDS_PrintSimInfo();
static void RSDS_PrintClosingInfo();

static void RSDSIF_AddDataToStats(unsigned int len);
static void RSDSIF_UpdateStats(unsigned int ImgLen, char const *ImgType, int Channel, int ImgWidth, int ImgHeight,
                               float SimTime);
static void RSDSIF_UpdateEndSimTime();

static void WriteImgDataToFile(char const *img, unsigned int ImgLen, char const *ImgType, int Channel, int ImgWidth,
                               int ImgHeight, float SimTime);
static void WriteEmbeddedDataToCSVFile(char const *data, unsigned int dataLen, int Channel, float SimTime,
                                       char const *AniMode);
static void PrintEmbeddedData(char const *data, unsigned int dataLen);

static int EnsureDirExists(const char *path)
{
    if (path == NULL || path[0] == '\0') return -1;
    // mkdir returns 0 on success; on Windows it returns -1 if exists too, so we ignore EEXIST-like failures.
    if (mkdir(path, 0777) == 0) return 0;
    return 0;
}

static void BuildRunDir()
{
    // default root if not set
    if (RSDScfg.OutputRoot[0] == '\0') {
        strncpy(RSDScfg.OutputRoot, "./dataset", sizeof(RSDScfg.OutputRoot) - 1);
        RSDScfg.OutputRoot[sizeof(RSDScfg.OutputRoot) - 1] = '\0';
    }

    EnsureDirExists(RSDScfg.OutputRoot);

    time_t t = time(NULL);
    struct tm *tm_info = localtime(&t);

    char ts[64];
    strftime(ts, sizeof(ts), "run_%Y%m%d_%H%M%S", tm_info);

    snprintf(RSDScfg.RunDir, sizeof(RSDScfg.RunDir), "%s/%s", RSDScfg.OutputRoot, ts);
    EnsureDirExists(RSDScfg.RunDir);

    // reset counters per process start
    memset(gFrameCount, 0, sizeof(gFrameCount));

    printf("RSDS: saving to %s\n", RSDScfg.RunDir);
}

/*
 ** RSDS_RecvHdr
 **
 ** Scan TCP/IP Socket and writes to buffer
 */
static int
RSDS_RecvHdr(int sock, char *hdr)
{
    int const HdrSize  = 64;
    int       len      = 0;
    int       nSkipped = 0;
    int       i;

    while (1) {
        if (RSDScfg.TerminationRequested) {
            return -1;
        }
        for (; len < HdrSize; len += i) {
            if ((i = recv(sock, hdr + len, HdrSize - len, RSDScfg.RecvFlags)) <= 0) {
                if (!RSDScfg.TerminationRequested) {
                    printf("RSDS_RecvHdr Error during recv (received: '%s' (%d))\n", hdr, len);
                }
                return -1;
            }
        }
        if (hdr[0] == '*' && hdr[1] >= 'A' && hdr[1] <= 'Z') {
            /* remove white spaces at end of line */
            while (len > 0 && hdr[len - 1] <= ' ') {
                len--;
            }
            hdr[len] = 0;
            if (RSDScfg.Verbose == 1 && nSkipped > 0) {
                printf("RSDS: HDR resync, %d bytes skipped\n", nSkipped);
            }
            return 0;
        }
        for (i = 1; i < len && hdr[i] != '*'; i++)
            ;
        len      -= i;
        nSkipped += i;
        memmove(hdr, hdr + i, len);
    }
}

/*
 ** RSDS_Connect
 **
 ** Connect over TCP/IP socket
 */
static int
RSDS_Connect(void)
{
#ifdef WIN32
    WSADATA WSAdata;
    if (WSAStartup(MAKEWORD(2, 2), &WSAdata) != 0) {
        fprintf(stderr, "RSDS: WSAStartup ((2,2),0) => %d\n", WSAGetLastError());
        return -1;
    }
#endif

    struct sockaddr_in DestAddr;
    struct hostent    *he;
    int                tries = RSDScfg.ConnectionTries;

    if ((he = gethostbyname(RSDScfg.MovieHost)) == NULL) {
        fprintf(stderr, "RSDS: unknown host: %s\n", RSDScfg.MovieHost);
        return -2;
    }
    DestAddr.sin_family      = AF_INET;
    DestAddr.sin_port        = htons((unsigned short) RSDScfg.MoviePort);
    DestAddr.sin_addr.s_addr = *(unsigned *) he->h_addr;
    RSDScfg.sock             = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);

    while (connect(RSDScfg.sock, (struct sockaddr *) &DestAddr, sizeof(DestAddr)) < 0 && tries > 0) {
        fprintf(stderr, "RSDS: can't connect '%s:%d'\n", RSDScfg.MovieHost, RSDScfg.MoviePort);
        if (tries > 1) {
            fprintf(stderr, "\tretrying in 1 second... (%d)\n", --tries);
            fflush(stderr);
#ifdef WIN32
            Sleep(1000);
#else
            sleep(1);
#endif
        } else {
            return -4;
        }
    }
    if (RSDS_RecvHdr(RSDScfg.sock, RSDScfg.sbuf) < 0) {
        return -3;
    }

    printf("RSDS: Connected: %s\n", RSDScfg.sbuf + 1);

    memset(RSDScfg.sbuf, 0, 64);

    return 0;
}

// on a system with properly configured timers, calling this function should need less then 0.1us
static inline double
GetTime()   // in seconds
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec + tv.tv_usec * 1e-6;
}

/*
 ** RSDS_GetData
 **
 ** data and image processing
 */
static int
RSDS_GetData(void)
{
    unsigned int len = 0;
    int          res = 0;

    /* Variables for Image Processing */
    char         ImgType[32], AniMode[16];
    int          ImgWidth, ImgHeight, Channel;
    float        SimTime;
    unsigned int ImgLen, dataLen;

    if (sscanf(RSDScfg.sbuf, "*RSDS %d %31s %f %dx%d %d", &Channel, ImgType, &SimTime, &ImgWidth, &ImgHeight, &ImgLen)
        == 6) {
        RSDSIF_UpdateStats(ImgLen, ImgType, Channel, ImgWidth, ImgHeight, SimTime);

        if (RSDScfg.Verbose == 1) {
            printf("%-6.3f : %-2d : %-8s %dx%d %d\n", SimTime, Channel, ImgType, ImgWidth, ImgHeight, ImgLen);
        }

        if (ImgLen > 0) {
            char *img = (char *) malloc(ImgLen);
            if (!img) {
                printf("RSDS: malloc failed (%u bytes)\n", ImgLen);
                return -1;
            }
            for (len = 0; len < ImgLen; len += res) {
                if ((res = recv(RSDScfg.sock, img + len, ImgLen - len, RSDScfg.RecvFlags)) <= 0) {
                    printf("RSDS: Socket Reading Failure\n");
                    free(img);
                    break;
                }
            }

            // save the data to disk
            WriteImgDataToFile(img, ImgLen, ImgType, Channel, ImgWidth, ImgHeight, SimTime);

            free(img);

            RSDSIF_AddDataToStats(len);
        }
        RSDSIF_UpdateEndSimTime();
    } else if (sscanf(RSDScfg.sbuf, "*RSDSEmbeddedData %d %f %d %15s", &Channel, &SimTime, &dataLen, AniMode) == 4) {
        if (RSDScfg.Verbose == 1) {
            printf("Embedded Data: %d %f %d %s\n", Channel, SimTime, dataLen, AniMode);
        }

        if (dataLen > 0) {
            char *data = (char *) malloc(dataLen);
            if (!data) {
                printf("RSDS: malloc failed (%u bytes)\n", dataLen);
                return -1;
            }

            for (len = 0; len < dataLen; len += res) {
                if ((res = recv(RSDScfg.sock, data + len, dataLen - len, RSDScfg.RecvFlags)) <= 0) {
                    printf("RSDS: Socket Reading Failure\n");
                    free(data);
                    break;
                }
            }

            WriteEmbeddedDataToCSVFile(data, dataLen, Channel, SimTime, AniMode);
            if (RSDScfg.Verbose == 1) {
                PrintEmbeddedData(data, dataLen);
            }

            free(data);
        }
    } else {
        if (RSDScfg.Verbose) {
            printf("RSDS: not handled: %s\n", RSDScfg.sbuf);
        }
    }

    return 0;
}

/*
 ** RSDS_Init
 **
 ** Initialize Data Struct
 */
static void
RSDS_Init(void)
{
    RSDScfg.MovieHost                  = "localhost";
    RSDScfg.MoviePort                  = 2210;
    RSDScfg.Verbose                    = 0;
    RSDScfg.SaveFormat                 = SaveFormat_DataNotSaved;
    RSDScfg.EmbeddedDataCollectionFile = NULL;
    RSDScfg.RecvFlags                  = 0;
    RSDScfg.ConnectionTries            = 5;
    RSDScfg.TerminationRequested       = 0;

    strncpy(RSDScfg.OutputRoot, "./dataset", sizeof(RSDScfg.OutputRoot) - 1);
    RSDScfg.OutputRoot[sizeof(RSDScfg.OutputRoot) - 1] = '\0';
    RSDScfg.RunDir[0] = '\0';

    RSDSIF.tFirstDataTime = 0.0;
    RSDSIF.tStartSim      = 0.0;
    RSDSIF.tEndSim        = 0.0;
    RSDSIF.tLastSimTime   = -1.0;
    RSDSIF.nImagesSim     = 0;
    RSDSIF.nImagesTotal   = 0;
    RSDSIF.nBytesTotal    = 0;
    RSDSIF.nBytesSim      = 0;
    RSDSIF.nChannels      = 0;
}

static void
RSDS_PrintSimInfo()
{
    double dtSimReal = RSDSIF.tEndSim - RSDSIF.tStartSim;
    if (dtSimReal > 1.0) {
        printf("\nLast Simulation------------------\n");
        double MiBytes = RSDSIF.nBytesSim / (1024.0 * 1024.0);
        printf("Duration: %.3f (real) %.3f (sim) -> x%.2f\n", dtSimReal, RSDSIF.tLastSimTime,
               RSDSIF.tLastSimTime / dtSimReal);
        printf("Channels: %d\n", RSDSIF.nChannels);
        printf("Images:   %lu (%.3f FPS)\n", RSDSIF.nImagesSim, RSDSIF.nImagesSim / dtSimReal);
        printf("Bytes:    %.3f MiB (%.3f MiB/s)\n\n", MiBytes, MiBytes / dtSimReal);
    }
    if (RSDScfg.EmbeddedDataCollectionFile != NULL) {
        fflush(RSDScfg.EmbeddedDataCollectionFile);
    }
}

static void
RSDS_PrintClosingInfo()
{
    double dtSession = RSDSIF.tEndSim - RSDSIF.tFirstDataTime;
    printf("\n-> Closing RSDS-Client...\n");

    if (dtSession > 1.0) {
        RSDS_PrintSimInfo();
        printf("Session--------------------------\n");
        double MiBytes = RSDSIF.nBytesTotal / (1024.0 * 1024.0);
        printf("Duration: %g seconds\n", dtSession);
        printf("Images:   %lu (%.3f FPS)\n", RSDSIF.nImagesTotal, RSDSIF.nImagesTotal / dtSession);
        printf("Bytes:    %.3f MiB (%.3f MiB per second)\n", MiBytes, MiBytes / dtSession);
    }
    fflush(stdout);

    if (RSDScfg.EmbeddedDataCollectionFile != NULL) {
        fclose(RSDScfg.EmbeddedDataCollectionFile);
        RSDScfg.EmbeddedDataCollectionFile = NULL;
    }
}

static void
RSDSIF_AddDataToStats(unsigned int len)
{
    RSDSIF.nImagesTotal++;
    RSDSIF.nBytesTotal += len;
    RSDSIF.nImagesSim++;
    RSDSIF.nBytesSim += len;
}

static void
RSDSIF_UpdateStats(unsigned int ImgLen, char const *ImgType, int Channel, int ImgWidth, int ImgHeight, float SimTime)
{
    if (RSDSIF.tFirstDataTime == 0.0) {
        RSDSIF.tFirstDataTime = GetTime();
    }

    if (SimTime < 0.005 || RSDSIF.tLastSimTime < 0) {
        if (Channel == 0) {
            if (RSDSIF.tLastSimTime > 0) {
                RSDS_PrintSimInfo();
            }
            printf("-> Simulation started... (@ %.3f)\n", SimTime);
            RSDSIF.tStartSim  = GetTime();
            RSDSIF.nBytesSim  = 0;
            RSDSIF.nImagesSim = 0;
            RSDSIF.nChannels  = 1;
        }
        if (RSDScfg.Verbose == 2) {
            printf("%-6.3f : %-2d : %-8s %dx%d %d\n", SimTime, Channel, ImgType, ImgWidth, ImgHeight, ImgLen);
        }
    }
    if (Channel == 0) {
        RSDSIF.tLastSimTime = SimTime;
    }

    if (Channel >= RSDSIF.nChannels) {
        RSDSIF.nChannels = (unsigned char)(Channel + 1);
    }
}

static void
RSDSIF_UpdateEndSimTime()
{
    RSDSIF.tEndSim = GetTime();
}

static void
WriteEmbeddedDataToCSVFile(char const *data, unsigned int dataLen, int Channel, float SimTime, char const *AniMode)
{
    if (RSDScfg.EmbeddedDataCollectionFile != NULL) {
        double      *buf = (double *) data;
        unsigned int len = dataLen / sizeof(double), i;

        fprintf(RSDScfg.EmbeddedDataCollectionFile, "%d,%f,%s", Channel, SimTime, AniMode);
        for (i = 0; i < len; i++) {
            fprintf(RSDScfg.EmbeddedDataCollectionFile, ",%f", buf[i]);
        }
        fprintf(RSDScfg.EmbeddedDataCollectionFile, "\n");
    }
}

static void
PrintEmbeddedData(char const *data, unsigned int dataLen)
{
    double      *buf = (double *) data;
    unsigned int len = dataLen / sizeof(double), i;
    for (i = 0; i < len; i++) {
        printf("(%d) %f ", i, buf[i]);
    }
    printf("\n");
}

static void
WriteImgDataToFile(char const *img, unsigned int ImgLen, char const *ImgType, int Channel, int ImgWidth, int ImgHeight,
                   float SimTime)
{
    (void)SimTime; // SimTime not used in filename anymore (we use counters)

    // ensure camera dir exists
    char camDir[640];
    snprintf(camDir, sizeof(camDir), "%s/cam%02d", RSDScfg.RunDir, Channel);
    EnsureDirExists(camDir);

    unsigned long idx = gFrameCount[(unsigned char)Channel]++;

    char fname[768];
    char header[64];

    fname[0] = '\0';
    header[0] = '\0';

    switch (RSDScfg.SaveFormat) {
        case SaveFormat_PPM: {
            // typical for rgb
            snprintf(fname, sizeof(fname), "%s/frame_%08lu.ppm", camDir, idx);
            snprintf(header, sizeof(header), "P6\n%d %d\n255\n", ImgWidth, ImgHeight);
            break;
        }
        case SaveFormat_Raw: {
            snprintf(fname, sizeof(fname), "%s/frame_%08lu_%s.raw", camDir, idx, ImgType);
            break;
        }
        case SaveFormat_PGM_byte: {
            snprintf(fname, sizeof(fname), "%s/frame_%08lu_%s.pgm", camDir, idx, ImgType);
            snprintf(header, sizeof(header), "P5\n%d %d\n255\n", ImgWidth, ImgHeight);
            break;
        }
        case SaveFormat_PGM_short: {
            snprintf(fname, sizeof(fname), "%s/frame_%08lu_%s.pgm", camDir, idx, ImgType);
            snprintf(header, sizeof(header), "P5\n%d %d\n65535\n", ImgWidth, ImgHeight);
            break;
        }
        case SaveFormat_PGM_float: {
            snprintf(fname, sizeof(fname), "%s/frame_%08lu_%s.pgm", camDir, idx, ImgType);
            snprintf(header, sizeof(header), "P5\n%d %d\nfloat\n", ImgWidth, ImgHeight);
            break;
        }
        default:
            return; // not saving
    }

    FILE *fp = fopen(fname, "wb");
    if (fp == NULL) {
        printf("ERROR: could not write '%s'\n", fname);
        return;
    }

    if (RSDScfg.SaveFormat != SaveFormat_Raw) {
        fwrite(header, strlen(header), 1, fp);
    }

    fwrite(img, ImgLen, 1, fp);
    fclose(fp);
}

static void
termination_handler(int signum)
{
    (void)signum;
    RSDScfg.TerminationRequested = 1;
    RSDS_PrintClosingInfo();
#ifdef WIN32
    WSACleanup();
#endif
    exit(0);
}

int
main(int argc, char *const *argv)
{
    int   i;
    char *appname = argv[0];

    RSDS_Init();

    while (*++argv != NULL) {
        if (strcmp(*argv, "-v") == 0) {
            RSDScfg.Verbose = 1;
        } else if (strcmp(*argv, "-V") == 0) {
            RSDScfg.Verbose = 2;
        } else if (strcmp(*argv, "-h") == 0) {
            printf("%s - IPG Automotive GmbH\n", appname);
            printf("Usage: %s [options] [host]\n", appname);
            printf("Options:\n");
            printf("  -t <n>       tries n times to connect (default = 5)\n");
            printf("  -v           verbose output\n");
            printf("  -V           less verbose output\n");
            printf("  -p <port>    RSDS port (default = 2210)\n");
            printf("  -s <format>  save picture data to:\n");
            printf("               raw  (.raw)\n");
            printf("               g8   (.pgm 8bpp)\n");
            printf("               g16  (.pgm 16bpp)\n");
            printf("               gf   (.pgm float)\n");
            printf("               ppm  (.ppm rgb)\n");
            printf("  -o <dir>     output root dir (default = ./dataset)\n");
            printf("  -e <file>    collect embedded data in CSV file\n");
            printf("Host:\n");
            printf("  default = localhost\n");
            fflush(stdout);
            return 0;
        } else if (strcmp(*argv, "-p") == 0 && argv[1]) {
            RSDScfg.MoviePort = atoi(*++argv);
        } else if (strcmp(*argv, "-t") == 0 && argv[1]) {
            RSDScfg.ConnectionTries = atoi(*++argv);
        } else if (strcmp(*argv, "-o") == 0 && argv[1]) {
            strncpy(RSDScfg.OutputRoot, *++argv, sizeof(RSDScfg.OutputRoot) - 1);
            RSDScfg.OutputRoot[sizeof(RSDScfg.OutputRoot) - 1] = '\0';
        } else if (strcmp(*argv, "-s") == 0 && argv[1]) {
            ++argv;
            if (strcmp(*argv, "raw") == 0) {
                RSDScfg.SaveFormat = SaveFormat_Raw;
            } else if (strcmp(*argv, "g8") == 0) {
                RSDScfg.SaveFormat = SaveFormat_PGM_byte;
            } else if (strcmp(*argv, "g16") == 0) {
                RSDScfg.SaveFormat = SaveFormat_PGM_short;
            } else if (strcmp(*argv, "gf") == 0) {
                RSDScfg.SaveFormat = SaveFormat_PGM_float;
            } else if (strcmp(*argv, "ppm") == 0) {
                RSDScfg.SaveFormat = SaveFormat_PPM;
            } else {
                printf("Unknown -s format: %s\n", *argv);
            }
        } else if (strcmp(*argv, "-e") == 0 && argv[1]) {
            FILE *fp = fopen(*++argv, "w");
            if (fp != NULL) {
                RSDScfg.EmbeddedDataCollectionFile = fp;
            } else {
                printf("Could not open embedded data file for writing: %s\n", *argv);
            }
        } else if (**argv != '-') {
            RSDScfg.MovieHost = *argv;
        }
    }

    if (signal(SIGINT, termination_handler) == SIG_IGN) {
        signal(SIGINT, SIG_IGN);
    }

    // create run folder once per client start
    BuildRunDir();

    if ((i = RSDS_Connect()) != 0) {
        fprintf(stderr, "Can't initialise RSDS Client (returns %d, %s)\n",
                i, i == -4 ? "No server" : strerror(errno));
        RSDS_PrintClosingInfo();
        return 1;
    }

    while (RSDS_RecvHdr(RSDScfg.sock, RSDScfg.sbuf) == 0) {
        if (RSDScfg.TerminationRequested) {
            break;
        }
        RSDS_GetData();
        fflush(stdout);
    }

    RSDS_PrintClosingInfo();

#ifdef WIN32
    closesocket(RSDScfg.sock);
    WSACleanup();
#else
    close(RSDScfg.sock);
#endif

    return 0;
}
