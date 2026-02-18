#include "driverlib.h"
#include "device.h"
#include "board.h"
#include "c2000ware_libraries.h"
#include "stdio.h"
#include "math.h"


//for the pwm scheduler
// with clock divider is 128
#define ZC_PERIOD       7813U    // 10 ms  calculation (100MHz*10msec)/128
    


#define PWM_PERIOD 10000 //20khz

volatile uint16_t currentDuty = 5000; //volatile is used since it is modified in interrupt , 75% duty cycle
volatile uint32_t FIRE_DELAY = 6250; // 8 ms  calculation (100MHz*8msec)/128 clk divider 
volatile uint32_t FIRE_WIDTH = 782; //1ms


//for tripping logic
volatile uint16_t schedState = 0;
//const float ADC_SCALE = 325.0f / 4096.0f;


//flags used
volatile bool pwm_flag = false;


void initEPWM1(void);
void initZVCInput(void);
void initADC(void);
void initSCIA(void);
void initepwm_scheduler(void);


void sendSCIText(char *msg);
void readADC(uint16_t *result1);


__interrupt void xint1_ISR(void);
__interrupt void epwmSchedulerISR(void) ;




void main(void)
{
    // Initialize device clock and peripherals
    Device_init();
    // Disable pin locks and enable internal pull-ups.
    Device_initGPIO();
    // Initialize PIE and clear PIE registers. Disables CPU interrupts.
    Interrupt_initModule();
    // Initialize the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    Interrupt_initVectorTable();


    Interrupt_register(INT_XINT1, &xint1_ISR);
    Interrupt_register(INT_EPWM4 , &epwmSchedulerISR);


    // PinMux and Peripheral Initialization by me
    Board_init();
    initEPWM1();
    initZVCInput();
    initADC();
    initSCIA();
    initepwm_scheduler();


    // C2000Ware Library initialization
    C2000Ware_libraries_init();
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    // Enable Global Interrupt (INTM) and real time interrupt (DBGM)
    EINT;
    ERTM;
   
    char buffer2[100];
    // RMS Calculation Variables
    uint16_t adc = 0;


    while(1)
    {

        readADC(&adc);
        // 1. Calculate raw value
        uint32_t raw_calc = ((uint32_t)adc * 6250) / 4096;
       
        // 2. Apply Clamping (The "Floor" and "Ceiling")
        if (raw_calc < 400)
        {
            FIRE_DELAY = 400;
        }
        else
        {
            FIRE_DELAY = raw_calc;
        }

        EPWM_setCounterCompareValue(EPWM4_BASE, EPWM_COUNTER_COMPARE_A, FIRE_DELAY);
        EPWM_setCounterCompareValue(EPWM4_BASE, EPWM_COUNTER_COMPARE_B, FIRE_DELAY + FIRE_WIDTH);

        sprintf(buffer2, "ADC: %d \r\n",adc); //  | Sin RMS: %d\r\n, (int)final_rms
        sendSCIText(buffer2);
    }
}


//ISR
__interrupt void xint1_ISR(void)
{
    // trip EPWM when zero crossimg detected
    EPWM_forceTripZoneEvent(EPWM6_BASE, EPWM_TZ_FORCE_EVENT_OST);
    schedState = 0;


    EPWM_setInterruptSource(EPWM4_BASE, EPWM_INT_TBCTR_U_CMPA);
    EPWM_setTimeBaseCounter(EPWM4_BASE, 0);
    EPWM_setTimeBaseCounterMode(EPWM4_BASE, EPWM_COUNTER_MODE_UP);


    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}


__interrupt void epwmSchedulerISR(void)
{
    if (schedState == 0)
    {
        // PWM ON
        EPWM_clearTripZoneFlag(EPWM6_BASE, EPWM_TZ_FLAG_OST);
        schedState = 1;
        EPWM_setInterruptSource(EPWM4_BASE, EPWM_INT_TBCTR_U_CMPB);
    }
    else
    {
        // PWM OFF
        EPWM_forceTripZoneEvent(EPWM6_BASE, EPWM_TZ_FORCE_EVENT_OST);
        schedState = 0;
        // freeze the scheduler
        EPWM_setTimeBaseCounterMode(EPWM4_BASE, EPWM_COUNTER_MODE_STOP_FREEZE);
        EPWM_setInterruptSource(EPWM4_BASE, EPWM_INT_TBCTR_U_CMPA);
    }


    EPWM_clearEventTriggerInterruptFlag(EPWM4_BASE);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP3);
}




void readADC(uint16_t *result1)
{
    // Force BOTH SOC0 and SOC1 to start
    ADC_forceSOC(ADCA_BASE, ADC_SOC_NUMBER0 );
    while (!ADC_getInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1));
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    *result1 = ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0); // Result of SOC0 (ADCIN6)
}    


//adc initializationfor output and input
void initADC(void)
{
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCA);
    ADC_setVREF(ADCA_BASE, ADC_REFERENCE_INTERNAL, ADC_REFERENCE_3_3V);
    ADC_setPrescaler(ADCA_BASE, ADC_CLK_DIV_4_0);
    ADC_enableConverter(ADCA_BASE);
    DEVICE_DELAY_US(1000);
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_SW_ONLY, ADC_CH_ADCIN6, 15);// look here to know the pins
    ADC_setInterruptSource(ADCA_BASE, ADC_INT_NUMBER1, ADC_SOC_NUMBER0);
   
    ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
}


// for serial communication UART
void initSCIA(void)
{
    GPIO_setPinConfig(GPIO_28_SCIA_RX);
    GPIO_setPinConfig(GPIO_29_SCIA_TX);
    GPIO_setDirectionMode(28, GPIO_DIR_MODE_IN);
    GPIO_setPadConfig(28, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(28, GPIO_QUAL_ASYNC);
    GPIO_setDirectionMode(29, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(29, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(29, GPIO_QUAL_ASYNC);
    SCI_setConfig(SCIA_BASE, DEVICE_LSPCLK_FREQ, 115200, SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE);
    SCI_enableFIFO(SCIA_BASE);
    SCI_resetChannels(SCIA_BASE);
    SCI_resetRxFIFO(SCIA_BASE);
    SCI_resetTxFIFO(SCIA_BASE);
    SCI_enableModule(SCIA_BASE);
    SCI_enableTxModule(SCIA_BASE);
    SCI_enableRxModule(SCIA_BASE);
}


//for serial communication to print
void sendSCIText(char *msg)
{
     while (*msg)
    {
        SCI_writeCharBlockingFIFO(SCIA_BASE, *msg++);
    }
}


void initEPWM1(void)
{
    GPIO_setPinConfig(GPIO_10_EPWM6A);
    GPIO_setPadConfig(10, GPIO_PIN_TYPE_STD);


    EPWM_setClockPrescaler(EPWM6_BASE, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(EPWM6_BASE, PWM_PERIOD);
    EPWM_setTimeBaseCounterMode(EPWM6_BASE, EPWM_COUNTER_MODE_UP);
    EPWM_setPhaseShift(EPWM6_BASE, 0);
   
    EPWM_setCounterCompareValue(EPWM6_BASE, EPWM_COUNTER_COMPARE_A, currentDuty);


    EPWM_setActionQualifierAction(EPWM6_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);
    EPWM_setActionQualifierAction(EPWM6_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);


    EPWM_setTripZoneAction(EPWM6_BASE, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(EPWM6_BASE, EPWM_TZ_ACTION_EVENT_TZB, EPWM_TZ_ACTION_LOW);
    EPWM_clearTripZoneFlag(EPWM6_BASE, EPWM_TZ_FLAG_OST);
}


//sheduler pwm
void initepwm_scheduler(void)
{
    GPIO_setPinConfig(GPIO_6_EPWM4A);
    GPIO_setPadConfig(6, GPIO_PIN_TYPE_STD);
   
    EPWM_setClockPrescaler(EPWM4_BASE, EPWM_CLOCK_DIVIDER_128, EPWM_HSCLOCK_DIVIDER_1);


    EPWM_setTimeBasePeriod(EPWM4_BASE, ZC_PERIOD);
    EPWM_setTimeBaseCounter(EPWM4_BASE, 0);


    EPWM_setTimeBaseCounterMode(EPWM4_BASE, EPWM_COUNTER_MODE_STOP_FREEZE);
    EPWM_setPhaseShift(EPWM6_BASE, 0);
   
    EPWM_setCounterCompareValue(EPWM4_BASE, EPWM_COUNTER_COMPARE_A, FIRE_DELAY);


     EPWM_setCounterCompareValue(EPWM4_BASE, EPWM_COUNTER_COMPARE_B, FIRE_DELAY + FIRE_WIDTH);


    EPWM_setInterruptSource(EPWM4_BASE,
                             EPWM_INT_TBCTR_U_CMPA);


    EPWM_enableInterrupt(EPWM4_BASE);
    EPWM_setInterruptEventCount(EPWM4_BASE, 1);
    Interrupt_enable(INT_EPWM4);
}


void initZVCInput(void)
{
    GPIO_setPinConfig(GPIO_12_GPIO12);
    GPIO_setDirectionMode(12, GPIO_DIR_MODE_IN);
    GPIO_setQualificationMode(12, GPIO_QUAL_ASYNC);//used to reduse noise it takes 6 samples
     //(value*2)/system clk , time period between each sample is set by this code acording to the givem value the time is 100ns


    GPIO_setInterruptPin(12, GPIO_INT_XINT1);
    GPIO_setInterruptType(GPIO_INT_XINT1, GPIO_INT_TYPE_BOTH_EDGES);
    GPIO_enableInterrupt(GPIO_INT_XINT1);
    Interrupt_enable(INT_XINT1);
}


//
// End of File
//
