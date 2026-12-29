//
// ASCIIController.c :  

// This example code runs on a CME Device connected to a host. By default the code assumes the host
// will send ASCII commands on SerialPort1. However there are other possibilies for interface ports
// such as Ethernet (TCP). Also there is no requirement the commands are ASCII code.
// The commmand processor is a low priority task which is always waiting for a new command when its
// not currently processing a command.
// This can also be thought of as a translation layer between the host protocol and the PMD Magellan. 
// 
// 

//The ASCII interface can be any unused port on any device
#define ASCII_INTERFACE_PORT_Device1Port3
//#define ASCII_INTERFACE_PORT_Device2Port3
//#define ASCII_INTERFACE_PORT_Device3TCP


#include "c-motion.h"
#include "PMDdiag.h"
#include "PMDperiph.h"
#include "PMDdevice.h"
#include "PMDsys.h"
#include "Export.h"

#define MAJOR_VERSION 1
#define MINOR_VERSION 0
#define MAX_ARGS 10
#define MAX_LINE 100

USER_CODE_VERSION(MAJOR_VERSION, MINOR_VERSION)

int Parse(char* data, int bytesReceived);
PMDAxisHandle* X;
PMDAxisHandle* Y;
PMDAxisHandle* Z;

void ProcessCommands(void* TaskParam);

typedef struct {
    PMDint32 Xs;
    PMDint32 Ys;
    PMDint32 Zs;
} Station;

Station post[]=
{{0, 0, -800},
 { -1000, 2200, -530 },
 { -1000, 1100, -530 },
 { 2000, 3300, -1020 }};     

PMDPeriphHandle hPeriph;

USER_CODE_TASK(NSeriesION)
{
    PMDresult result = PMD_NOERROR; // result value used by the PMD_RESULT macro.
    PMDInterfaceType Interface = InterfaceSerial;
    PMDuint32 vmajor, vminor;
    int error, tasknumber;
    size_t stacksize = 500;
    PMDTaskPriority priority = PMDTaskPriority_Low;
    void* parameter = NULL;
    
    PMDprintf("\n\n*** ASCII Controller.c ***\n");

  
    // Open and create PMDPeriphHandles, PMDDeviceHandles and PMDUtilDeviceHandles for each
    // device in the project.
    PMDOpenDevices();

    // Open and create a PMDAxisHandle and PMDUtilAxisHandle for each axis in the project.
    PMDOpenAxes();

    // To Do:  Modify the code below based on how many axes there are in your system.  This case assumes 3.
    // These are the axis handle pointers which rename the axis in the Pro-Motion project. These correspondence to named project axis handles as defined in Export.c/.h genrated by Pro-Motion.
	X = phDevice1Axis1;
	Y = phDevice2Axis1;
    Z = phDevice3Axis1;

    // Reset each devices in the project to insure they are in their default configuration
    PMDResetDevices();

    // Confirm each connected PMD product type matches the expected product type in the project.
    PMDCheckProductTypes();

    // Program each device and axis in the project with control settings. Program util
    // settings such as physical units and scale factors for each axis in the project.
    PMDProgramSettings();

    // Next, energize each axis according to their exported operating configuration. Energizing
    // here means that control loops, amplifier operation (motor output) is activated, and required
    // motor operation initialization such as phase initialization is executed.
    // 
    // When complete, each energized axis is ready to be operated according to its programmed
    // operating mode. For example, a servo motor axis operating with trajectory generator and
    // downstream control loops active after being energized will have the position
    // loop active, and be ready to receive profile move commands.
    // 
    // To allow the order of axis energization to be controlled, or to allow some axes not to be
    // energized at all, the sequence below energizes one axis at a time, accepting an
    // axis_num_ID as an argument, the correspondence to named project axis handles for which is
    // defined in util.h.

    for (int axis = 0; axis < num_axes; axis++)
    {
        PMDEnergizeAxis(axis);
    }

    // This completes the axis initialization sequence. At this point all axes should be energized
    // and able to receive profile commands or other control commands according to their programmed
    // operating mode. A typical next step for positioning motion systems is to home each axis, but
    // this is ultimately up to the user to determine.
    
#ifdef ASCII_INTERFACE_PORT_Device1Port3
     PMDSerialPort serialport = PMDSerialPort3;
     PMDprintf("Opening serial port COM%d\n", serialport + 1);
     PMD_ABORTONERROR(PMDDeviceOpenPeriphSerial(&hPeriph, NULL, serialport, PMDSerialBaud115200, PMDSerialParityNone, PMDSerialStopBits1));
#endif

#ifdef ASCII_INTERFACE_PORT_Device2Port3
     PMDSerialPort serialport = PMDSerialPort3;
     PMDprintf("Opening serial port COM%d\n", serialport + 1);
     PMD_ABORTONERROR(PMDDeviceOpenPeriphSerial(&hPeriph, phDevice2, serialport, PMDSerialBaud115200, PMDSerialParityNone, PMDSerialStopBits1));
#endif

#ifdef ASCII_INTERFACE_PORT_Device3TCP
     PMDuint32 IPaddress = PMD_IP4_ADDR(0, 0, 0, 0);
     PMDuint32 portnum = 44444;
     PMDprintf("Opening a TCP port \n");
     PMD_ABORTONERROR(PMDDeviceOpenPeriphTCP(&hPeriph, NULL, IPaddress, portnum, PMD_WAITFOREVER)); 
#endif

    // Start Command Processor Task
    tasknumber = PMDTaskCreate(ProcessCommands, "ProcessCommandTaskInfo", stacksize, parameter, priority);

    // do other tasks here, such as a main loop, or other tasks that are running in parallel with the command processor.
    while (1)
    {
        PMDTaskWait(1000);
    }

    PMDCloseHandles();
    PMDprintf("Done\r\n");

    PMDTaskAbort(0);
}


void ProcessCommands(void* TaskParam)
{
    PMDresult result;
    char data[MAX_LINE];
    char data1[MAX_LINE];
    PMDuint32 bytesReceived, i;
    int parse_err = -1;
       
	// loop waiting for data from the host
    while (1)
    {
        // Wait for data to be sent from the host
        PMDprintf("\r\nWaiting for command from the host...\r\n");
        // wait for first byte
        result = PMDPeriphReceive(&hPeriph, &data, &bytesReceived, 1, 0x7FFFFFFF);   // Wait forever
        // Wait 5ms for remaining bytes
        result = PMDPeriphReceive(&hPeriph, &data1, &bytesReceived, 20, 5);

        for (i = 0; i < bytesReceived; i++)
        {
            data[i + 1] = data1[i];
        }

        bytesReceived++;
        parse_err = Parse(data, bytesReceived);
		if (parse_err)
        {
            PMDprintf("Parse error: %d\n", parse_err);
         //   return parse_err;
        }
    }
      
}


PMDresult WaitForMotionComplete(PMDAxisHandle* hAxis, PMDuint32 timeoutms)
{
    PMDresult result;
    PMDuint32 starttime,sampletime,timeout_cycles;
    PMDuint16 status;
    PMDGetTime(hAxis, &starttime);
    status = 0;

	PMDGetSampleTime(hAxis,&sampletime);
    timeout_cycles=timeoutms*1000.0/sampletime;

    while (!status)
    {
        PMDuint32 currenttime;
        PMDGetTime(hAxis, &currenttime);
        if (currenttime - starttime > timeout_cycles)
        {
            PMDprintf("Timeout waiting for motion complete\n");
            return PMD_ERR_Timeout;
        }
        PMDGetEventStatus(hAxis, &status);
        status &= PMDEventStatusMotionComplete;
    }
    return PMD_ERR_OK;
}

    
//typedef void (*CommandFunc)(int argc, char* argv[]);
typedef void (*CommandFunc)(PMDAxisHandle* axis, char* arg1, char* arg2);

typedef struct {
    const char* name;
    CommandFunc func;
} Command;

// forware declations
void cmd_help(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_set(PMDAxisHandle* axis, char* arg1, char *arg2);
void cmd_set_pos(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_set_vel(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_set_acc(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_status(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_init(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_update(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_reset(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_stop(PMDAxisHandle* axis, char* arg1, char* arg2);
void cmd_pick(PMDAxisHandle* axis, char* arg1, char* arg2);



Command commands[] = {
    {"HELP",    cmd_help},
    {"INIT",    cmd_init},
    {"POS",     cmd_set_pos},
    {"UPDATE",  cmd_update},
    {"VEL",     cmd_set_vel},
    {"ACC",     cmd_set_acc},
    {"STOP",    cmd_stop},
    {"RESET",   cmd_reset},
    {"STATUS",  cmd_status},
    {"PICK",    cmd_pick }

};

const int command_count = sizeof(commands) / sizeof(commands[0]);

// Command handlers
void cmd_help(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    char String1[100];
    int i;
    PMDresult result;
    strcpy(String1, "Available Commands:\n");
    for (i = 0; i < command_count; i++)
    {
		strcat(String1, " ");
		strcat(String1, commands[i].name);
    }
    strcat(String1, "\n");
    
    result = PMDPeriphSend(&hPeriph, String1, strlen(String1), 1000);
	PMDprintf("%s", String1);


}

void cmd_set_pos(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    PMDint32 position = atoi(arg1);
    PMDSetPosition(axis, position);
    PMDprintf("Setting position %d\n", position);
}

void cmd_set_vel(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    PMDint32 velocity = atoi(arg1);
    PMDSetVelocity(axis, velocity);
    PMDprintf("Setting velocity %d\n", velocity);
}

void cmd_set_acc(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    PMDint32 acceleration = atoi(arg1);
    PMDSetAcceleration(axis, acceleration);
    PMDprintf("Setting acceleration %d\n", acceleration);
}

void cmd_update(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    PMDUpdate(axis);
    PMDprintf("Updating..\n");
}

void cmd_stop(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    PMDSetStopMode(axis, PMDStopModeAbrupt);
    PMDUpdate(axis);
    PMDprintf("Stopping..\n");
}

void cmd_reset(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    PMDReset(axis);
    PMDprintf("Resetting..\n");
}

void cmd_status(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    PMDuint16 status;
    PMDresult result;
    PMDint32 actpos;
    char String1[20];
	char String2[20];

    PMDGetActualPosition(axis, &actpos);
    PMDGetEventStatus(axis, &status);
    itoa(status,arg1,10);
    strcat(arg1, "\n");

	strcpy(String2, "Actual Position: ");
    strcpy(String1, "Event Status:");
    
    itoa(actpos, arg2, 10);
    strcat(arg2, "\n");

    strcat(String1, arg1);
	strcat(String2, arg2);   


	result = PMDPeriphSend(&hPeriph, String1, strlen(String1), 1000);
    result = PMDPeriphSend(&hPeriph, String2, strlen(String2), 1000);

    printf("System status: %s %s", String1, String2);
}

void cmd_init(PMDAxisHandle* axis, char* arg1, char* arg2)
{
    printf("System initialized\n");
}

void cmd_pick(PMDAxisHandle* m_axis, char* arg1, char* arg2)
{
	int stn_num = atoi(arg1);
	int timeoutms = 10000;
    
    PMDprintf("Picking from Station %d...",stn_num);

	//Move to safe Z height
    PMDSetVelocity(Z, 1000);
    PMDSetAcceleration(Z, 1000);
    PMDSetPosition(Z, 0);
	PMDResetEventStatus(Z, 0xFFFE);
    PMDUpdate(Z);
    WaitForMotionComplete(Z,timeoutms);

    //Move above station
    PMDSetVelocity(X, 2000);
    PMDSetAcceleration(X, 800);
    PMDSetVelocity(Y, 2000);
    PMDSetAcceleration(Y, 800);

    PMDSetPosition(X, post[stn_num-1].Xs);
    PMDSetPosition(Y, post[stn_num-1].Ys);
    PMDResetEventStatus(X, 0xFFFE);
    PMDResetEventStatus(Y, 0xFFFE);
    
    // Start motion on X and Y
    PMDUpdate(X);
    PMDUpdate(Y);

    //PMDMultiUpdate(X,0x03);  This command can be used on multi-axis products like the Machine Controller  
        
	//Wait for motion on X and Y to complete
    WaitForMotionComplete(X, timeoutms);
    WaitForMotionComplete(Y, timeoutms);

    // Move down to station Z
    PMDSetPosition(Z, post[stn_num-1].Zs);
    PMDResetEventStatus(Z, 0xFFFE);
    PMDUpdate(Z);
    WaitForMotionComplete(Z, timeoutms);

    //Close Gripper

	// Move up to safe Z height
    PMDSetPosition(Z, 0);
    PMDResetEventStatus(Z, 0xFFFE);
    PMDUpdate(Z);
    WaitForMotionComplete(Z, timeoutms);

    PMDprintf("Pick Complete.\n");
 
}



PMDAxisHandle* MapToAxis(char * axis_str)
{
        
    if (strcmp(axis_str, "X") == 0)
        return X;
    if (strcmp(axis_str, "Y") == 0)
        return Y;
    if (strcmp(axis_str, "Z") == 0)
        return Z;
    else
        return NULL;
}   


int Parse(char* data, int bytesReceived)
{
        char* argv[MAX_ARGS];
        int argc = 0;
        char arg2[10];
		char first_arg[20];
        char second_arg[20];
		char axis_arg[10];
		PMDAxisHandle* cmd_axis;

		// remove \r\n from the end of the string
        char* data_nocr = strtok(data, "\n");
        // parse command
        char* cmd = strtok(data_nocr , " ");
        //parse axis
		char* axis = strtok(NULL, " ");  //NULL becuase strtok continues from the previous string
         //parse first argument
        char* arg1 = strtok(NULL, " ");  //NULL becuase strtok continues from the previous string
    
        if(axis==NULL)
        {
            strcpy(axis_arg, "no axis");
		}
        else
        {
            strcpy(axis_arg, axis);
  		}
        
        if (arg1 == NULL)
        {
            strcpy(first_arg, "no argument");
	    }
        else
        {
            strcpy(first_arg, arg1);
        }

        cmd_axis=MapToAxis(axis_arg);
		
		//Special commands: INIT <all axes>, HELP, PICK, PLACE, do not require an axis to be specified at this point. 
        // If the axis is specified, we will use the specified axis handle.
        if (cmd_axis==NULL)
        {
            if ((strcmp(cmd, "INIT") != 0) && (strcmp(cmd, "HELP") != 0))
            {
                //The argument to PICK and PLACE is the station number, not an axis.  
                if ((strcmp(cmd, "PICK") == 0) || (strcmp(cmd, "PLACE") == 0))
                {
                    strcpy(first_arg, axis_arg);
                }
                else
                {
                    PMDprintf("Invalid axis: %s\n\r", axis_arg);
                    return 0;
                }
            }
        }
      

		///  search command table for command and call the corresponding function              
        for (int i = 0; i < command_count; i++)
        {
            if (strcmp(cmd, commands[i].name) == 0)
            {
                commands[i].func(cmd_axis, first_arg, second_arg);
               return 0;
            }
        }
        printf("Unknown command: %s\n", cmd);
        return -1;
 }


