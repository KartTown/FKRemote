#include "ArduinoLowPower.h"

#define DEBUG_MODE 0

#define PB_START 8              //Pin used for up trigger
#define PB_STOP 2               //Pin used for down trigger

#define T_D 100                 //Debounce delay 
#define T_F 10000               //Fault time: if either button is held for 10s or more, this registers as a fault and resets to the OFF state
#define T_S 3600000             //Sleep time: if no button is pressed for 10m or more, put the device to sleep

static unsigned long lastStart = 0;
static unsigned long lastStop = 0;

static unsigned long timeActive = 0;
static unsigned long timeFirstActive = 0;

static unsigned long timeOff = 0;
static unsigned long timeFirstOff = 0;

enum State{
  OFF,
  START,
  STOP,
  FAULT
};

//State value 
static State state = State::OFF;

// State change flag
volatile byte stateChanged = LOW;

// Push button values
volatile byte startState = HIGH;
volatile byte stopState = HIGH;

//Command byte array
static byte command[] = {
  0x7E,                     //0: Start delimiter - 7E - Do Not Change
  0x00,                     //1: Frame data length MSB - 0 - Do Not Change
  0x0F,                     //2: Frame data length LSB - F - Do Not Change
  0x10,                     //3: Frame type: Transmit Request - Do Not Change
  0x00,                     //4: Frame ID - Do Not Change
  0x00, 0x00, 0x00, 0x00,   //5-12: 64-bit dest. address - Do Not Change
  0x00, 0x00, 0xFF, 0xFF,
  0xFF, 0xFF,               //13,14: 16-bit dest. address - FFFF is for Broadcast - Do Not Change  
  0x00,                     //15: Broadcast radius - Do Not Change     
  0x00,                     //16: Options - Do Not Change
  0x6E,                     //17: RF Data
  0x00,                     //18: Checksum  
  }; 

void initIO()
{
  //Reduce clock speed from 32.768kHz to 8.192kHz
  GCLK->GENDIV.reg = GCLK_GENDIV_DIV(4) |          // Divide the 32.768kHz clock source by divisor 4
                     GCLK_GENDIV_ID(6);            // Select Generic Clock (GCLK) 6 (as used in the low power library)  
  //These are unused peripherals to disable
  /*
  AHBMASK:    CLK_HPBA_AHB CLK_HPBB_AHB CLK_HPBC_AHB CLK_DSU_AHB CLK_NVMCTRL_AHB CLK_DMAC_AHB CLK_USB_AHB
  APBAMASK:   CLK_PAC0_APB CLK_PM_APB CLK_SYSCTRL_APB CLK_GCLK_APB CLK_WDT_APB CLK_RTC_APB CLK_EIC_APB
  APBBMASK:   CLK_PAC1_APB CLK_DSU_APB CLK_NVMCTRL_APB CLK_PORT_APB CLK_DMAC_APB CLK_USB_APB
  APBCMASK:   CLK_SERCOM0_APB CLK_SERCOM1_APB CLK_SERCOM2_APB CLK_SERCOM3_APB CLK_SERCOM4_APB 
              CLK_SERCOM5_APB CLK_TCC0_APB CLK_TCC1_APB CLK_TCC2_APB CLK_TC3_APB CLK_TC4_APB CLK_TC5_APB CLK_ADC_APB CLK_DAC_APB
  */
  
  //AHB
  PM->AHBMASK.reg &= ~PM_AHBMASK_USB;

  //APBA

  //APBB  
  PM->APBBMASK.reg &= ~PM_APBBMASK_USB;

  //APBC
  //PM->APBCMASK.reg &= ~PM_APBCMASK_SERCOM0; //Serial1: needed for XBEE communication: https://learn.sparkfun.com/tutorials/adding-more-sercom-ports-for-samd-boards/all
  PM->APBCMASK.reg &= ~PM_APBCMASK_SERCOM1;   //SPI: Not needed
  PM->APBCMASK.reg &= ~PM_APBCMASK_SERCOM2;   //Not needed
  PM->APBCMASK.reg &= ~PM_APBCMASK_SERCOM3;   //I2C: Not needed
  PM->APBCMASK.reg &= ~PM_APBCMASK_SERCOM4;   //Not needed    
  PM->APBCMASK.reg &= ~PM_APBCMASK_SERCOM5;   //Not needed
  PM->APBCMASK.reg &= ~PM_APBCMASK_TCC0;
  PM->APBCMASK.reg &= ~PM_APBCMASK_TCC1;
  PM->APBCMASK.reg &= ~PM_APBCMASK_TCC2;
  PM->APBCMASK.reg &= ~PM_APBCMASK_TC3;
  PM->APBCMASK.reg &= ~PM_APBCMASK_TC4;
  PM->APBCMASK.reg &= ~PM_APBCMASK_TC5;
  PM->APBCMASK.reg &= ~PM_APBCMASK_ADC; 
  PM->APBCMASK.reg &= ~PM_APBCMASK_DAC; 

  /*
  ADC->CTRLA.bit.ENABLE = 0;
  DAC->CTRLA.bit.ENABLE = 0;
  AC->CTRLA.bit.ENABLE = 0;           //Analog comparator
  I2S->CTRLA.bit.ENABLE = 0;          //Inter-IC sound
  SERCOM0->SPI.CTRLA.bit.ENABLE = 0;  //SPI
  SERCOM1->SPI.CTRLA.bit.ENABLE = 0;    
  */

  //These are unused IO pins, make sure they're not floating
  pinMode(3,INPUT_PULLUP);
  pinMode(4,INPUT_PULLUP);
  pinMode(5,INPUT_PULLUP);
  pinMode(6,INPUT_PULLUP);
  pinMode(7,INPUT_PULLUP);  //Connected to battery monitor/charger alarm 
  pinMode(9,INPUT_PULLUP);
  pinMode(11,INPUT_PULLUP);
  pinMode(12,INPUT_PULLUP);
  pinMode(13,OUTPUT);       //Connected to D13 LED
  
  //These are the IO pins we use
  pinMode(PB_START,INPUT_PULLUP);   //Enable pullup resistor for up trigger
  pinMode(PB_STOP,INPUT_PULLUP);    //Enable pullup resistor for down trigger
  
  digitalWrite(13,LOW);

  LowPower.attachInterruptWakeup(PB_START,event,CHANGE);
  LowPower.attachInterruptWakeup(PB_STOP,event,CHANGE);
}

void setup() { 
  #if DEBUG_MODE == 1 
  SerialUSB.begin(9600);
  delay(10);
  #else 
  USBDevice.detach();
  #endif

  //Start serial communication with XBee at 9600 baud
  Serial1.begin(9600);              
  delay(10);

  //Set up IO pins
  initIO();
}

void loop() {
  //Check if any of the button values were changed
  readStop();
  readStart();
  updateState();
  monitorStateFault();

  if(!stateChanged){
    LowPower.idle();
    return;
  }
    
  #if DEBUG_MODE == 1
  SerialUSB.print("Sending:");
  #endif    
  sendCommand();
  stateChanged = LOW;        
}

void sendCommand()
{
  switch (state)
  {
    case START:
    start();
    break;
    case STOP:
    stop();
    break;
    case OFF:
    default:
    off();
    break;    
  }
}

void updateChecksum()
{
  byte checksum = 0x00;
  for(int i = 3; i < 18; i++)
    checksum += command[i];
  command[18] = ~checksum;

  #if DEBUG_MODE == 1
  SerialUSB.print("Checksum:");
  SerialUSB.println(command[18],HEX);  
  #endif  
}

void start()
{
  //Relay 1 ON (checksum->8E)  
  command[17] = 0x65;
  updateChecksum();
  Serial1.write(command,sizeof(command));
}

void stop()
{
  //Relay 2 ON (checksum->8D)
  command[17] = 0x66;
  updateChecksum();
  Serial1.write(command,sizeof(command));
}

void off()
{
  //All relays OFF (checksum->85)
  command[17] = 0x6E;
  updateChecksum();
  Serial1.write(command,sizeof(command));
}

void readStart()
{
  byte current = digitalRead(PB_START);

  //Debounce
  if((millis() - lastStart) < T_D) return;

  lastStart = millis();
  
  update:
  //Update value
  startState = current;
}

void readStop()
{
  byte current = digitalRead(PB_STOP);

  //Debounce
  if((millis() - lastStop) < T_D) return;

  lastStop = millis();

  update:
  //Update value
  stopState = current;
}

void updateState()
{   
  State newState = state;

  //If in fault state, ignore the active states & just check for off state
  if(state == State::FAULT) 
    goto off;
  
  //Stop take priority
  if((stopState==LOW)&&(startState==HIGH)){
    newState = State::STOP;
    timeActive = millis() - timeFirstActive;
    goto end;
  }
  //Then start
  if((startState==LOW)&&(stopState==HIGH)){
    newState = State::START;
    timeActive = millis() - timeFirstActive;
    goto end;
  }

  off:
  //Then off
  if((stopState==HIGH)&&(startState==HIGH)){
    newState = State::OFF;
    timeOff = millis() - timeFirstOff;
    goto end;
  }
  
  //Anything else is a fault
  newState = State::FAULT;  
  
  end:
  stateChanged = (newState==state)?LOW:HIGH; 
  state = newState; 
  
  if(!stateChanged)
    return;

  //If we just entered an active (start/stop) state, reset the timer
  byte activeState = ((state == State::START) || (state == State::STOP));
  byte offState = (state == State::OFF);

  if(activeState == HIGH){ 
    timeFirstActive = millis();
    timeActive = 0;
  }
    
  //If we just entered off state, reset the timer 
  if(/*activeState*/state == State::OFF)  
  {
    timeFirstOff = millis();
    timeOff = 0;
  }

  #if DEBUG_MODE == 1
  switch(state){
    case State::OFF:
    SerialUSB.println("OFF");
    break;
    case State::START:
    SerialUSB.println("START");
    break;
    case State::STOP:
    SerialUSB.println("STOP");
    break;
    default:
    SerialUSB.println("FAULT");
    break;            
  }
  #endif
}

void monitorStateFault()
{
  byte activeState = ((state == State::START) || (state == State::STOP));
  byte faultState = ((activeState == HIGH) && (timeActive > T_F));

  if(faultState == LOW) return;

  stateChanged = faultState;
  state = State::FAULT;
}

void event()
{
  
}

void monitorSleep()
{
  byte offState = (state == State::OFF);
  byte sleepState = ((offState == HIGH)&&(timeOff > T_S));

  if(sleepState == LOW) return;

  #if DEBUG_MODE == 1
  SerialUSB.println("SLEEP");
  USBDevice.detach();
  #endif

  LowPower.deepSleep();
}

void wakeUp()
{
  byte offState = (state == State::OFF);
  byte sleepState = ((offState == HIGH)&&(timeOff > T_S));

  if(sleepState == LOW) return;
    
  timeOff = 0;

  #if DEBUG_MODE == 1
  USBDevice.init();
  USBDevice.attach();
  SerialUSB.println("WAKE");
  #endif
}