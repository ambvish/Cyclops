/*
 * open_interface.c
 *
 *  Created on: Mar 11, 2016
 *      Author: nbergman
 *  Updated on: Aug 22, 2019
 *		Author: Isaac Rex
 */


/*
 * Open Interface
 *
 *  Created on: Mar 3, 2016
 *      Author: Noah Bergman, Eric Middleton, dmlarson
 */

#include "open_interface.h"

#define OI_OPCODE_START 128
#define OI_OPCODE_BAUD 129
#define OI_OPCODE_CONTROL 130
#define OI_OPCODE_SAFE 131
#define OI_OPCODE_FULL 132
#define OI_OPCODE_POWER 133 // POWER DOWN ROOMBA
#define OI_OPCODE_SPOT 134
#define OI_OPCODE_CLEAN 135
#define OI_OPCODE_MAX 136
#define OI_OPCODE_DRIVE 137
#define OI_OPCODE_MOTORS 138
#define OI_OPCODE_LEDS 139
#define OI_OPCODE_SONG 140
#define OI_OPCODE_PLAY 141
#define OI_OPCODE_SENSORS 142
#define OI_OPCODE_FORCEDOCK 143

#define OI_OPCODE_PWM_MOTORS 144
#define OI_OPCODE_DRIVE_WHEELS 145
#define OI_OPCODE_DRIVE_PWM 146
#define OI_OPCODE_OUTPUTS 147
#define OI_OPCODE_STREAM 148
#define OI_OPCODE_QUERY_LIST 149
#define OI_OPCODE_DO_STREAM 150
#define OI_OPCODE_SEND_IR_CHAR 151
#define OI_OPCODE_SCRIPT 152
#define OI_OPCODE_PLAY_SCRIPT 153
#define OI_OPCODE_SHOW_SCRIPT 154
#define OI_OPCODE_WAIT_TIME 155
#define OI_OPCODE_WAIT_DISTANCE 156
#define OI_OPCODE_WAIT_ANGLE 157
#define OI_OPCODE_WAIT_EVENT 158

#define OI_OPCODE_RESET 7 // RESET ROOMBA - GO TO
#define OI_OPCODE_STOP 173
#define OI_OPCODE_SCHEDULE 167
#define OI_OPCODE_SCHED_LED 162 // MONDAY THROUGH SUNDAY LEDS
#define OI_OPCODE_7SEG 163


// Contains Packets 7-26
#define OI_SENSOR_PACKET_GROUP0 0
// Contains Packets 7-16
#define OI_SENSOR_PACKET_GROUP1 1
// Contains Packets 17-20
#define OI_SENSOR_PACKET_GROUP2 2
// Contains Packets 21-26
#define OI_SENSOR_PACKET_GROUP3 3
// Contains Packets 27-34
#define OI_SENSOR_PACKET_GROUP4 4
// Contains Packets 35-42
#define OI_SENSOR_PACKET_GROUP5 5
// Contains Packets 7-42
#define OI_SENSOR_PACKET_GROUP6 6
// Contains Packets 7-58 For Use With Create 2 Only
#define OI_SENSOR_PACKET_GROUP100 100
// Contains Packets 43-58 For Use With Create 2 Only
#define OI_SENSOR_PACKET_GROUP101 101
// Contains Packets 46-51 For Use With Create 2 Only
#define OI_SENSOR_PACKET_GROUP106 106
// Contains Packets 54-58 For Use With Create 2 Only
#define OI_SENSOR_PACKET_GROUP107 107

#define SENSOR_PACKET_SIZE 80

float motor_cal_factor_L = 1.00;
float motor_cal_factor_R = 1.00;

/// Initialize the iRobot open interface without updating a struct
/// internal function
void oi_init_noupdate(void);

///	\brief Initialize UART3 for OI Communication and Debugging
///	internal function
void oi_uartInit(void);

/// Set baud to 115200
void oi_uartFastMode(void);

/// transmit character
///	internal function
void oi_uartSendChar(char data);

/// transmit character array
///	internal function
void uart_sendStr(const char *theData);

/// Receive from UART
///	internal function
char oi_uartReceive(void);

/// Parse data from iRobot into oi_t struct
void oi_parsePacket(oi_t *self, uint8_t packet[]);

/// Send large data set from array
///	internal function
void oi_uartSendBuff(const uint8_t theData[], uint8_t theSize);

/// Helper function to convert big-endian integer from pointer into little
/// endian integer
/// internal function
int16_t oi_parseInt(uint8_t *theInt);

/// Allocate and clear all memory for OI Struct
oi_t *oi_alloc()
{
	return calloc(1, sizeof(oi_t));
}


/// Free memory from pointer to Open Interface Struct
void oi_free(oi_t *self)
{
    free(self);

    // Send the stop command to the iRobot
    oi_close();
}

void oi_init_noupdate()
{
    timer_init();
    oi_uartInit();
    oi_uartSendChar(OI_OPCODE_START);
    timer_waitMillis(20);

    oi_uartSendChar(OI_OPCODE_FULL); // Use full mode, unrestricted control
    timer_waitMillis(20);
    oi_uartSendChar(OI_OPCODE_DO_STREAM);
    oi_uartSendChar(0); // pause any previous stream
    oi_setWheels(0, 0);
    oi_setLeds(1, 1, 7, 255);

    oi_shutoff_init(); // allows for pushbutton SW2 on PF0 to kill oi
}

/**
 * Initialize open interface communication with IRobot.
 *
 * This function needs to be called to setup UART and other
 * OI peripherals
 *
 *
 */
void oi_init(oi_t *self)
{
    oi_init_noupdate();

    oi_update(self);
    oi_update(self); // Call twice to clear distance/angle

}

void oi_close()
{
    oi_setWheels(0, 0);
    oi_uartSendChar(OI_OPCODE_STOP);
}

/// Update all sensor and store in oi_t struct
int oi_update(oi_t *self)
{
    uint8_t sensorBuffer[SENSOR_PACKET_SIZE];
    unsigned int started;
    unsigned int value;
    int i, error = -4;

    started = timer_getMillis();
    while (!(UART4_FR_R & 0x10)) {
        value = UART4_DR_R; // discard stale bytes
        if (timer_getMillis() - started >= 100) {
            self->distance = 0;
            self->angle = 0;
            self->oiMode = 0;
            oi_setWheels(0, 0);
            return -5;
        }
    }
    UART4_RSR_R = 0; // clear receive errors
    oi_uartSendChar(OI_OPCODE_SENSORS);
    oi_uartSendChar(OI_SENSOR_PACKET_GROUP100);
    started = timer_getMillis();

    for (i = 0; i < SENSOR_PACKET_SIZE; i++) {
        while (UART4_FR_R & 0x10) {
            if (timer_getMillis() - started >= 100) {
                break;
            }
        }
        if (UART4_FR_R & 0x10) {
            error = i == 0 ? -1 : -2;
            break;
        }
        value = UART4_DR_R;
        if (value & 0xF00) {
            error = -3;
            break;
        }
        sensorBuffer[i] = value & 0xFF;
    }

    if (i != SENSOR_PACKET_SIZE || sensorBuffer[40] > 3 ||
        sensorBuffer[1] > 1 || sensorBuffer[2] > 1 ||
        sensorBuffer[3] > 1 || sensorBuffer[4] > 1 ||
        sensorBuffer[5] > 1 || sensorBuffer[6] > 1 ||
        abs(oi_parseInt(sensorBuffer + 48)) > 500 ||
        abs(oi_parseInt(sensorBuffer + 50)) > 500) {
        self->distance = 0;
        self->angle = 0;
        self->oiMode = 0;
        oi_setWheels(0, 0);
        timer_waitMillis(25);
        return error;
    }

    oi_parsePacket(self, sensorBuffer);
    timer_waitMillis(25);
    return 1;
}

void oi_parsePacket(oi_t *self, uint8_t packet[])
{
    self->wheelDropLeft = !!(packet[0] & 0x08);
    self->wheelDropRight = !!(packet[0] & 0x04);
    self->bumpLeft = !!(packet[0] & 0x02);
    self->bumpRight = packet[0] & 0x01;

    self->wallSensor = packet[1];

    self->cliffLeft = packet[2];
    self->cliffFrontLeft = packet[3];
    self->cliffFrontRight = packet[4];
    self->cliffRight = packet[5];

    self->virtualWall = packet[6];

    self->overcurrentLeftWheel = !!(packet[7] & 0x10);
    self->overcurrentRightWheel = !!(packet[7] & 0x08);
    self->overcurrentMainBrush = !!(packet[7] & 0x04);
    self->overcurrentSideBrush = packet[7] & 0x01;

    self->dirtDetect = packet[8];

    // Byte 9 unused

    self->infraredCharOmni = packet[10];

    self->buttonClock = !!(packet[11] & 0x80);
    self->buttonSchedule = !!(packet[11] & 0x40);
    self->buttonDay = !!(packet[11] & 0x20);
    self->buttonHour = !!(packet[11] & 0x10);
    self->buttonMinute = !!(packet[11] & 0x08);
    self->buttonDock = !!(packet[11] & 0x04);
    self->buttonSpot = !!(packet[11] & 0x02);
    self->buttonClean = packet[11] & 0x01;

    self->chargingState = packet[16];
    self->batteryVoltage = oi_parseInt(packet + 17);
    self->batteryCurrent = oi_parseInt(packet + 19);
    self->batteryTemperature = packet[21];
    self->batteryCharge = oi_parseInt(packet + 22);
    self->batteryCapacity = oi_parseInt(packet + 24);

    self->wallSignal = oi_parseInt(packet + 26);

    self->cliffLeftSignal = oi_parseInt(packet + 28);
    self->cliffFrontLeftSignal = oi_parseInt(packet + 30);
    self->cliffFrontRightSignal = oi_parseInt(packet + 32);
    self->cliffRightSignal = oi_parseInt(packet + 34);

    // Bytes 36-38 unused

    self->chargingSourcesAvailable = packet[39];
    self->oiMode = packet[40];

    self->songNumber = packet[41];
    self->songPlaying = packet[42];

    self->numberOfStreamPackets = packet[43];

    self->requestedVelocity = oi_parseInt(packet + 44);
    self->requestedRadius = oi_parseInt(packet + 46);
    self->requestedRightVelocity = oi_parseInt(packet + 48);
    self->requestedLeftVelocity = oi_parseInt(packet + 50);
    self->leftEncoderCount = oi_parseInt(packet + 52);
    self->rightEncoderCount = oi_parseInt(packet + 54);

    self->lightBumperRight = !!(packet[56] & 0x20);
    self->lightBumperFrontRight = !!(packet[56] & 0x10);
    self->lightBumperCenterRight = !!(packet[56] & 0x08);
    self->lightBumperCenterLeft = !!(packet[56] & 0x04);
    self->lightBumperFrontLeft = !!(packet[56] & 0x02);
    self->lightBumperLeft = packet[56] & 0x01;

    self->lightBumpLeftSignal = oi_parseInt(packet + 57);
    self->lightBumpFrontLeftSignal = oi_parseInt(packet + 59);
    self->lightBumpCenterLeftSignal = oi_parseInt(packet + 61);
    self->lightBumpCenterRightSignal = oi_parseInt(packet + 63);
    self->lightBumpFrontRightSignal = oi_parseInt(packet + 65);
    self->lightBumpRightSignal = oi_parseInt(packet + 67);

    self->infraredCharLeft = packet[69];
    self->infraredCharRight = packet[70];

    self->leftMotorCurrent = oi_parseInt(packet + 71);
    self->rightMotorCurrent = oi_parseInt(packet + 73);
    self->mainBrushMotorCurrent = oi_parseInt(packet + 75);
    self->sideBrushMotorCurrent = oi_parseInt(packet + 77);

    self->stasis = packet[79];

    self->distance = oi_getDistance(self);
    self->angle = oi_getDegrees(self);
}

inline int16_t oi_parseInt(uint8_t *theInt)
{
    return (theInt[0] << 8) | theInt[1];
}

/// \brief Set the LEDS on the Create
/// \param play_led 0=off, 1=on
/// \param advance_led 0=off, 1=on
/// \param power_color (0-255), 0=green, 255=red
/// \param power_intensity (0-255) 0=off, 255=full intensity
void oi_setLeds(uint8_t play_led, uint8_t advance_led, uint8_t power_color, uint8_t power_intensity)
{
    // LED Opcode
    oi_uartSendChar(OI_OPCODE_LEDS);

    // Set the Play and Advance LEDs
    oi_uartSendChar(advance_led << 3 && play_led << 2);

    // Set the power led color
    oi_uartSendChar(power_color);

    // Set the power led intensity
    oi_uartSendChar(power_intensity);
}

/// \brief Set direction and speed of the robot's wheels
/// \param linear velocity in mm/s values range from -500 -> 500 of right wheel
/// \param linear velocity in mm/s values range from -500 -> 500 of left wheel
void oi_setWheels(int16_t right_wheel, int16_t left_wheel)
{
    right_wheel = right_wheel * motor_cal_factor_R;
    left_wheel = left_wheel * motor_cal_factor_L;
    oi_uartSendChar(OI_OPCODE_DRIVE_WHEELS);
    oi_uartSendChar(right_wheel >> 8);
    oi_uartSendChar(right_wheel & 0xff);
    oi_uartSendChar(left_wheel >> 8);
    oi_uartSendChar(left_wheel & 0xff);
}

/// \brief Load song sequence
/// \param An integer value from 0 - 15 that acts as a label for note sequence
/// \param An integer value from 1 - 16 indicating the number of notes in the
/// sequence \param A pointer to a sequence of notes stored as integer values
/// \param A pointer to a sequence of durations that correspond to the notes
void oi_loadSong(int song_index, int num_notes, unsigned char *notes, unsigned char *duration)
{
    int i;
    oi_uartSendChar(OI_OPCODE_SONG);
    oi_uartSendChar(song_index);
    oi_uartSendChar(num_notes);
    for (i = 0; i < num_notes; i++) {
        oi_uartSendChar(notes[i]);
        oi_uartSendChar(duration[i]);
    }
}

/// Plays a given song; use oi_load_song(...) first
void oi_play_song(int index) {
    oi_uartSendChar(OI_OPCODE_PLAY);
    oi_uartSendChar(index);
}

/// Runs default go charge program; robot will search for dock
void go_charge(void) {
    char charging_state = 0;

    /*	//Calling demo that will cause Create to seek out home base
   oi_uartSendChar(OI_OPCODE_MAX);
   oi_uartSendChar(0x01);

   //Control is returned immediately, so need to check for docking status
   DDRB &= ~0x80; //Setting pin7 to input
   PORTB |= 0x80; //Setting pullup on pin7

   do {
   charging_state = PINB >> 7;
   } while (charging_state == 0);
   */
}

///	\brief Initialize UART3 for OI Communication and Debugging
///	internal function
void oi_uartInit(void)
{
    SYSCTL_RCGCGPIO_R |= 0x04;
    SYSCTL_RCGCUART_R |= 0x10;
    timer_waitMillis(1);
    GPIO_PORTC_AFSEL_R |= 0x30;
    GPIO_PORTC_PCTL_R = (GPIO_PORTC_PCTL_R & ~0x00FF0000) | 0x00110000;
    GPIO_PORTC_DEN_R |= 0x30;
    GPIO_PORTC_AMSEL_R &= ~0x30;
    GPIO_PORTC_DIR_R = (GPIO_PORTC_DIR_R & ~0x10) | 0x20;

    UART4_CTL_R = 0;
    UART4_IM_R = 0;
    UART4_CC_R = 0;
    UART4_IBRD_R = 8;
    UART4_FBRD_R = 44;
    UART4_LCRH_R = 0x70; // 8n1, fifo on
    UART4_RSR_R = 0;
    UART4_ICR_R = 0x7FF;
    UART4_CTL_R = 0x301;
}

/// transmit character
///	internal function
void oi_uartSendChar(char data)
{
    while ((UART4_FR_R & UART_FR_TXFF) != 0); // holds until no data in transmit buffer

    UART4_DR_R = data; // puts data in transmission buffer

    // For debugging
    // timer_waitMicros(1000);
}

char oi_uartReceive(void)
{
    static int count = 0;
    // uint32_t tempData; //used for error checking
    char data;

    while ((UART4_FR_R & UART_FR_RXFE))
        ; // wait here until data is recieved

    data = (char)(UART4_DR_R & 0xFF);

    count++;

    // ToDo: Implement error checking
    return data;
}

/// transmit character array
void oi_uartSendStr(const char *theData)
{
    while (*theData != '\0') {
        oi_uartSendChar(*theData);
        theData++;
    }
}

void oi_uartSendBuff(const uint8_t theData[], uint8_t theSize)
{
    int i;

    for (i = 0; i < theSize; i++) {
        oi_uartSendChar(theData[i]);
    }
}

char *oi_checkFirmware()
{
    const char FIRM_STR[] = "r3_robot/tags/";
    const char FIRM_END = ':';
    const uint8_t FIRM_STRLEN = 14;

    static char firmware[21];

    char buffer[512];
    uint16_t ptr;

    // Reset the iRobot
    oi_uartSendChar(OI_OPCODE_RESET);

    char c;
    while ((c = oi_uartReceive()) || 1) {
        buffer[ptr++] = c;

        // Do a string compare
        buffer[ptr] = '\0';
        if (ptr >= FIRM_STRLEN &&
            !strcmp(buffer + ptr - FIRM_STRLEN, FIRM_STR)) {
            ptr = 0;
            // Firmware version incoming
            while ((c = oi_uartReceive()) != FIRM_END) {
                firmware[ptr++] = c;
            }

            break;
        }
    }

    firmware[ptr] = '\0';

    return firmware;
}

/// initializes the user button to shut off OI
void oi_shutoff_init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x20;
    timer_waitMillis(1);
    GPIO_PORTF_LOCK_R = 0x4C4F434B;
    GPIO_PORTF_CR_R |= 0x01;
    GPIO_PORTF_AFSEL_R &= ~0x01;
    GPIO_PORTF_AMSEL_R &= ~0x01;
    GPIO_PORTF_PCTL_R &= ~0x0F;
    GPIO_PORTF_DIR_R &= ~0x01;
    GPIO_PORTF_DEN_R |= 0x01;
    GPIO_PORTF_PUR_R |= 0x01; // keep the stop button high
    GPIO_PORTF_IS_R &= ~0x01;
    GPIO_PORTF_IBE_R &= ~0x01;
    GPIO_PORTF_IEV_R &= ~0x01; // interrupt only when pressed
    GPIO_PORTF_ICR_R = 0x01;
    GPIO_PORTF_IM_R |= 0x01;
    NVIC_EN0_R |= 0x40000000;
    IntRegister(INT_GPIOF, GPIOF_Handler);
    IntMasterEnable();
}

void GPIOF_Handler(void)
{
    if (GPIO_PORTF_RIS_R & BIT0) {
        // shutoff button was pressed, turn off OI
        oi_close();

        GPIO_PORTF_ICR_R |= BIT0; // clear interrupt
    }
}

/**
 * Get the moved degrees from the previous call of oi_update
 * @author Isaac Rex
 *
 * @param self oi sensor
 */
static double oi_getDegrees(oi_t *self)
{
    return oi_getRadians(self) * 180.00 / M_PI;
}

/**
 * @brief Get the moved radians from the previous call of oi_update
 * @author Isaac Rex
 *
 * @param self Sensor data pointer
 * @return double number of radians turned since last call of oi_update
 */
static double oi_getRadians(oi_t *self)
{
    static int first_pass = 1;
    static int prevLeft = 0;
    static int prevRight = 0;

    if ((self->leftEncoderCount == prevLeft) &&
        (self->rightEncoderCount == prevRight)) {
        prevLeft = self->leftEncoderCount;
        prevRight = self->rightEncoderCount;
        return 0;
    }
    // ignore the first run, such that we do not have prevLeft or right=0, this
    // would give a very large degree moved.
    else if (first_pass) {
        // Gets processed durint oi_init()
        prevLeft = self->leftEncoderCount;
        prevRight = self->rightEncoderCount;
        first_pass = 0;
        return 0;
    }

    // get distance moved in mm for the left and right wheel
    // equation: ticks * (1/508.8)*72pi
    int16_t leftEncoderDiff = self->leftEncoderCount - prevLeft;
    int16_t rightEncoderDiff = self->rightEncoderCount - prevRight;
    // 508.8 encoder ticks per wheel revolution, wheel is 72π mm diameter
    double distLeft = (leftEncoderDiff) * (72.00 * M_PI / 508.8);
    double distRight = (rightEncoderDiff) * (72.00 * M_PI / 508.8);
    prevLeft = self->leftEncoderCount;
    prevRight = self->rightEncoderCount;

    // Radians = (distanceRight - distanceLeft) / wheel-base (per datatsheet)
    double radians = (distRight - distLeft) / 235.00;
    return (radians);
}

/**
 * @brief Returns the average distance traveled by each wheel since the last
 * call to oi_update
 * @author Isaac Rex
 *
 * @param self oi sensor
 * @return double average distance travled by each wheel since last call to oi_update()
 */
static double oi_getDistance(oi_t *self)
{
    static int prevLeft = 0;
    static int prevRight = 0;

    // get distance moved in mm for the left and right wheel
    // equation: ticks * (1/508.8)*72pi
    // update the previous values to be correct
    int16_t leftEncoderDiff = self->leftEncoderCount - prevLeft;
    int16_t rightEncoderDiff = self->rightEncoderCount - prevRight;
    double distLeft = (leftEncoderDiff) * (72 * M_PI / 508.8);
    double distRight = (rightEncoderDiff) * (72 * M_PI / 508.8);
    prevLeft = self->leftEncoderCount;
    prevRight = self->rightEncoderCount;

    // Total distance is average of both wheels' distance
    return (distLeft + distRight) / 2.00;
}

/**
 * @brief Sets the calibration factor for each of the motors. Defualt is 1
 * @author Isaac Rex
 *
 * @param left left motor calibration factor
 * @param right right motor calibration factor
 */
void oi_setMotorCalibration(double left, double right)
{
    motor_cal_factor_L = left;
    motor_cal_factor_R = right;
}

/**
 * @brief Returns the calibration factor set for the left motor.
 * @author Isaac Rex
 *
 * @return double left motor calibration factor
 */
double oi_getMotorCalibrationLeft(void) { return motor_cal_factor_L; }

/**
 * @brief Returns the calibration factor set for the right motor.
 * @author Isaac Rex
 *
 * @return double right motor calibration factor
 */
double oi_getMotorCalibrationRight(void) { return motor_cal_factor_R; }

