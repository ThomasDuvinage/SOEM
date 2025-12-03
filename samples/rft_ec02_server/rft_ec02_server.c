/**********************************************************************
 * RFT EC02 EtherCAT Server
 *********************************************************************/

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <inttypes.h>
#include <sys/ipc.h>
#include <sys/shm.h>

#include "soem/soem.h"

/***********************
 * GLOBALS
 ************************/

static ecx_contextt ctx;    
static uint8 IOmap[4096];

static OSAL_THREAD_HANDLE thread_ecatcheck;
static OSAL_THREAD_HANDLE thread_cmd;

static int expectedWKC = 0;
static volatile int wkc = 0;
static volatile int inOP = 0;
static uint8 currentgroup = 0;
static boolean needlf = FALSE;

/******** RFT CONSTANTS ********/

#define RFTEC02_SLAVE_ID       1
#define CMD_NONE               0
#define CMD_GET_PRODUCT_NAME   1
#define CMD_GET_SERIAL_NUMBER  2
#define CMD_GET_FIRMWARE_VER   3
#define CMD_SET_ID             4
#define CMD_GET_ID             5
#define CMD_SET_COMM_BAUDRATE  6
#define CMD_GET_COMM_BAUDRATE  7
#define CMD_SET_FT_FILTER      8
#define CMD_GET_FT_FILTER      9
#define CMD_FT_ONCE            10
#define CMD_FT_CONT            11
#define CMD_FT_CONT_STOP       12
#define CMD_SET_CONT_OUT_FRQ   15
#define CMD_GET_CONT_OUT_FRQ   16
#define CMD_SET_BIAS           17

#define OUTPUT_FRQ_200Hz       5
#define OUTPUT_FRQ_1000Hz      8

#define FILTER_NONE            0
#define FILTER_1ST_ORDER_LP    1

#define CUTOFF_20Hz            9

#define IDX_RAW_FT1 (16)
#define IDX_OVERLOAD (28)
#define IDX_ERRFLAG  (29)

/******** RFT DATA ********/
static unsigned char RFT_DATA_FIELD[17] = {0};
static short         RFT_FT_RAW[6] = {0};
static float         RFT_FT[6] = {0};
static float force_divider  = 50.0f;
static float torque_divider = 2000.0f;

/******** COMMAND PIPE ********/
static unsigned char configCmdType = CMD_NONE;
static unsigned char configParam[3] = {0};

/******** THREAD CONTROL ********/
static volatile int runMainLoop = 1;

/******** SHARED MEMORY ********/

static unsigned int *syncro = NULL;
static unsigned int *id_msg = NULL;
static float *ft_x=NULL,*ft_y=NULL,*ft_z=NULL,*t_x=NULL,*t_y=NULL,*t_z=NULL;

/****** SHM SYNC CONSTANTS *****/
#define RFT_START_MEASURING_TAG 1
#define RFT_RESET_BIAS 2

/**********************************************************************
 * UTILS
 *********************************************************************/
static void cvt2i16(short *val, unsigned char *src)
{
    unsigned char *tmp = (unsigned char *)val;
    tmp[0] = src[0];
    tmp[1] = src[1];
}

/**********************************************************************
 * APPLY OUTPUT COMMAND TO RFT SLAVE
 *********************************************************************/
static void write_RFT_command(void)
{
    uint8 *out = ctx.slavelist[RFTEC02_SLAVE_ID].outputs;

    if (configCmdType == CMD_NONE) {
        memset(out, 0, 4);
        return;
    }

    out[0] = configCmdType;
    out[1] = configParam[0];
    out[2] = configParam[1];
    out[3] = configParam[2];

    configCmdType = CMD_NONE;
    configParam[0] = configParam[1] = configParam[2] = 0;
}

/**********************************************************************
 * PARSE RFT SENSOR INPUT DATA
 *********************************************************************/
static void updateRFT_Data(void)
{
    uint8 *in = ctx.slavelist[RFTEC02_SLAVE_ID].inputs;

    for (int i=0;i<6;i++)
        cvt2i16(&RFT_FT_RAW[i], in + (IDX_RAW_FT1 + i*2));

    RFT_FT[0] = RFT_FT_RAW[0] / force_divider;
    RFT_FT[1] = RFT_FT_RAW[1] / force_divider;
    RFT_FT[2] = RFT_FT_RAW[2] / force_divider;
    RFT_FT[3] = RFT_FT_RAW[3] / torque_divider;
    RFT_FT[4] = RFT_FT_RAW[4] / torque_divider;
    RFT_FT[5] = RFT_FT_RAW[5] / torque_divider;
}

/**********************************************************************
 * COMMAND THREAD (Bias, Start, Stop, Filter, etc.)
 *********************************************************************/
OSAL_THREAD_FUNC commandThread(void *arg)
{
    (void)arg;
    char c;

    printf("Command thread started\n");

    while (runMainLoop) {
        c = getchar();

        if (c=='E' || c=='e') {
            printf("EXIT\n");
            runMainLoop = 0;
            break;
        }
        else if (c=='M'||c=='m') {      // Start
            printf("Start measurement\n");
            configCmdType = CMD_FT_CONT;
        }
        else if (c=='S'||c=='s') {
            printf("Stop measurement\n");
            configCmdType = CMD_FT_CONT_STOP;
        }
        else if (c=='B'||c=='b') {
            printf("Bias\n");
            configCmdType = CMD_SET_BIAS;
            configParam[0] = 1;
        }
        else if (c=='U'||c=='u') {
            printf("Unbias\n");
            configCmdType = CMD_SET_BIAS;
            configParam[0] = 0;
        }
        else if (c=='H'||c=='h') {
            printf("Set 1000 Hz\n");
            configCmdType = CMD_SET_CONT_OUT_FRQ;
            configParam[0] = OUTPUT_FRQ_1000Hz;
        }
        else if (c=='L'||c=='l') {
            printf("Set 200 Hz\n");
            configCmdType = CMD_SET_CONT_OUT_FRQ;
            configParam[0] = OUTPUT_FRQ_200Hz;
        }
        else if (c=='F'||c=='f') {
            printf("Filter ON\n");
            configCmdType = CMD_SET_FT_FILTER;
            configParam[0] = FILTER_1ST_ORDER_LP;
            configParam[1] = CUTOFF_20Hz;
        }
        else if (c=='R'||c=='r') {
            printf("Filter OFF\n");
            configCmdType = CMD_SET_FT_FILTER;
            configParam[0] = FILTER_NONE;
        }

        osal_usleep(100000);
    }

    printf("Command thread finished\n");
    return NULL;
}

/**********************************************************************
 * ECAT CHECK THREAD (watchdog)
 *********************************************************************/
OSAL_THREAD_FUNC ecatcheck(void *arg)
{
    (void)arg;

    while (1)
    {
        if (inOP && ((wkc < expectedWKC) || ctx.grouplist[currentgroup].docheckstate))
        {
            printf("ECAT CHECK: wkc=%d/%d\n", wkc, expectedWKC);

            ctx.grouplist[currentgroup].docheckstate = FALSE;
            ecx_readstate(&ctx);

            for (int i=1;i<=ctx.slavecount;i++) {
                ec_slavet *slave = &ctx.slavelist[i];

                if ((slave->group == currentgroup) &&
                    (slave->state != EC_STATE_OPERATIONAL))
                {
                    printf("Slave %d not OP. State=0x%02x\n", i, slave->state);

                    if (slave->state == (EC_STATE_SAFE_OP + EC_STATE_ERROR)) {
                        slave->state = (EC_STATE_SAFE_OP + EC_STATE_ACK);
                        ecx_writestate(&ctx, i);
                    }
                    else if (slave->state == EC_STATE_SAFE_OP) {
                        slave->state = EC_STATE_OPERATIONAL;
                        ecx_writestate(&ctx, i);
                    }
                    else if (slave->state > EC_STATE_NONE) {
                        if (ecx_reconfig_slave(&ctx, i, EC_TIMEOUTRET) >= EC_STATE_PRE_OP)
                            slave->islost = FALSE;
                    }
                    else if (!slave->islost) {
                        ecx_statecheck(&ctx, i, EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
                        if (slave->state == EC_STATE_NONE)
                            slave->islost = TRUE;
                    }
                }

                if (slave->islost) {
                    if (slave->state <= EC_STATE_INIT) {
                        if (ecx_recover_slave(&ctx, i, EC_TIMEOUTRET))
                            slave->islost = FALSE;
                    }
                }
            }
        }

        osal_usleep(10000);
    }

    return NULL;
}

/**********************************************************************
 * MAIN CYCLIC FUNCTION — EtherCAT Loop + Shared Memory Update
 *********************************************************************/
void rft_ec02_run(const char *ifname)
{
    printf("Initializing SOEM modern API...\n");

    if (!ecx_init(&ctx, ifname)) {
        printf("Failed to init on %s\n", ifname);
        return;
    }

    printf("ecx_init OK\n");

    if (ecx_config_init(&ctx) <= 0) {
        printf("No slaves found!\n");
        ecx_close(&ctx);
        return;
    }

    printf("%d slaves found\n", ctx.slavecount);

    ecx_config_map_group(&ctx, IOmap, 0);
    ecx_configdc(&ctx);

    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
    ecx_send_processdata(&ctx);
    ecx_receive_processdata(&ctx, EC_TIMEOUTRET);

    expectedWKC = (ctx.grouplist[0].outputsWKC * 2) + ctx.grouplist[0].inputsWKC;

    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);

    int chk = 40;
    do {
        ecx_send_processdata(&ctx);
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, 50000);
    } while (chk-- && (ctx.slavelist[0].state != EC_STATE_OPERATIONAL));

    if (ctx.slavelist[0].state != EC_STATE_OPERATIONAL) {
        printf("Slaves didn't reach OP\n");
        ecx_close(&ctx);
        return;
    }

    printf("Slaves in OPERATIONAL state!\n");
    inOP = 1;

    /******** CYCLIC LOOP ********/
    while (runMainLoop)
    {
        switch (*syncro) {
            case RFT_START_MEASURING_TAG:
                configCmdType = CMD_FT_CONT;
                printf("Start measuring \r\n");
                *syncro = RFT_RESET_BIAS;
                break;
            case RFT_RESET_BIAS:
                configCmdType = CMD_SET_BIAS;
                configParam[0] = 1;
                configParam[1] = configParam[2] = 0;
                *syncro = 0;
                printf("Reset bias \r\n");
                break;
            default:
                break;
        }

        write_RFT_command();

        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);

        updateRFT_Data();

        *ft_x = RFT_FT[0];
        *ft_y = RFT_FT[1];
        *ft_z = RFT_FT[2];
        *t_x  = RFT_FT[3];
        *t_y  = RFT_FT[4];
        *t_z  = RFT_FT[5];
        (*id_msg)++;

        usleep(100);
    }

    /******** SHUTDOWN ********/
    inOP = 0;
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    ecx_close(&ctx);

    printf("EtherCAT stopped.\n");
}

/**********************************************************************
 * MAIN
 *********************************************************************/
int main(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: ./rft_ec02_server eth0\n");
        return 1;
    }

    /******** SHM ********/
    int key = 980;
    syncro  = (unsigned int*) shmat(shmget(key+39*sizeof(unsigned int),sizeof(unsigned int),IPC_CREAT|0666),0,0);
    ft_x    = (float*)       shmat(shmget(key+40*sizeof(float),sizeof(float),IPC_CREAT|0666),0,0);
    ft_y    = (float*)       shmat(shmget(key+41*sizeof(float),sizeof(float),IPC_CREAT|0666),0,0);
    ft_z    = (float*)       shmat(shmget(key+42*sizeof(float),sizeof(float),IPC_CREAT|0666),0,0);
    t_x     = (float*)       shmat(shmget(key+43*sizeof(float),sizeof(float),IPC_CREAT|0666),0,0);
    t_y     = (float*)       shmat(shmget(key+44*sizeof(float),sizeof(float),IPC_CREAT|0666),0,0);
    t_z     = (float*)       shmat(shmget(key+45*sizeof(float),sizeof(float),IPC_CREAT|0666),0,0);
    id_msg  = (unsigned int*)shmat(shmget(key+46*sizeof(unsigned int),sizeof(unsigned int),IPC_CREAT|0666),0,0);

    *id_msg = 0;
    *syncro = 0;

    /******** THREADS ********/
    osal_thread_create(&thread_ecatcheck, 128000, &ecatcheck, NULL);
    osal_thread_create(&thread_cmd,       128000, &commandThread, NULL);

    /******** RUN LOOP ********/
    rft_ec02_run(argv[1]);

    printf("End program\n");
    return 0;
}
