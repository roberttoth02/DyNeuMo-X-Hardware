//ADS1299 specific library START
#include <SPI.h>

const int DRDY = 17;
const int CS = 7;
const int start_pin = 15;
const int n_pwdn_pin = 14;


#define ADS129X_POLLING

#ifndef ADS129X_POLLING
int ADS129X_CS;
long ADS129X_data[7];
bool ADS129X_newData;
void ADS129X_dataReadyISR();
#endif

#define ADS129X_REG_ID         0x00 // ID Control Register
#define ADS129X_REG_CONFIG1    0x01 // Configuration Register 1
#define ADS129X_REG_CONFIG2    0x02 // Configuration Register 2
#define ADS129X_REG_CONFIG3    0x03 // Configuration Register 3
#define ADS129X_REG_LOFF       0x04 // Lead-Off Control Register
#define ADS129X_REG_CH1SET     0x05 // Individual Channel Settings 1-8
#define ADS129X_REG_CH2SET     0x06 // ---
#define ADS129X_REG_CH3SET     0x07 // ---
#define ADS129X_REG_CH4SET     0x08 // ---
#define ADS129X_REG_CH5SET     0x09 // ---
#define ADS129X_REG_CH6SET     0x0A // ---
#define ADS129X_REG_CH7SET     0x0B // ---
#define ADS129X_REG_CH8SET     0x0C // ---
#define ADS129X_REG_RLD_SENSP  0x0D // Right Leg Drive, positive side
#define ADS129X_REG_RLD_SENSN  0x0E // Right Leg Drive, negative side
#define ADS129X_REG_LOFF_SENSP 0x0F // Lead-Off Detection, positive side
#define ADS129X_REG_LOFF_SENSN 0x10 // Lead-Off Detection, negative side
#define ADS129X_REG_LOFF_FLIP  0x11 // Lead-Off Detection, current direction
#define ADS129X_REG_LOFF_STATP 0x12 // Electrode Status, positive (read-only)
#define ADS129X_REG_LOFF_STATN 0x13 // Electrode Status, negative (read-only)
#define ADS129X_REG_GPIO       0x14 // General-Purpose I/O Register
#define ADS129X_REG_PACE       0x15 // PACE Detect Register
#define ADS129X_REG_RESP       0x16 // Respiration Control Register
#define ADS129X_REG_CONFIG4    0x17 // Configuration Register 4
#define ADS129X_REG_WCT1       0x18 // Wilson Central Terminal and Augmented Lead Control Register
#define ADS129X_REG_WCT2       0x19 // Wilson Central Terminal Control Register



//function to shift the buffer for EEG and append the new value
int len_eeg = 3000;
float dynamic_eeg_buff[3000];
float static_eeg_buff[3000];
float conversion_factor = (2*4.5/24)/(std::pow(2, 24))*100000;


void append(float* arr, float val, int len){
  //len of arr is always 3000
  for(int i=0; i<len-1; i++){
    arr[i] = arr[i+1];
  }
  arr[len-1] = val;
}


bool getData(long *buffer) {
  #ifndef ADS129X_POLLING
    if (ADS129X_newData) {
      ADS129X_newData = false;
      for (int i = 0; i < 7; i++) {
        buffer[i] = ADS129X_data[i];
      }
      return true;
    }
    return false;
  #else
    //if (digitalRead(DRDY) == LOW) {
      SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
      digitalWrite(CS, LOW);
      for(int i = 0; i<7; i++){
        long dataPacket = 0;
        for(int j = 0; j<3; j++){
          byte dataByte = SPI.transfer(0x00);
          dataPacket = (dataPacket<<8) | dataByte;
          Serial.print(dataByte);
          Serial.print(" ");
        }
        Serial.print(",");
        buffer[i] = dataPacket;
      }
      digitalWrite(CS, HIGH);
      SPI.endTransaction();
      Serial.print("\n");
      //return true;
    //}
    return false;
  #endif
}



#ifndef ADS129X_POLLING
/*
 * Interrupt that gets called when DRDY goes HIGH.
 * Transfers data and sets a flag.
 */
void ADS129X_dataReadyISR() {
  SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS, LOW);
  // status
  ((char*) ADS129X_data)[0*4+3] = 0;
  ((char*) ADS129X_data)[0*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[0*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[0*4+0] = SPI.transfer(0x00);
  // channel 1
  ((char*) ADS129X_data)[1*4+3] = 0;
  ((char*) ADS129X_data)[1*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[1*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[1*4+0] = SPI.transfer(0x00);
  // channel 2
  ((char*) ADS129X_data)[2*4+3] = 0;
  ((char*) ADS129X_data)[2*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[2*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[2*4+0] = SPI.transfer(0x00);
  // channel 3
  ((char*) ADS129X_data)[3*4+3] = 0;
  ((char*) ADS129X_data)[3*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[3*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[3*4+0] = SPI.transfer(0x00);
  // channel 4
  ((char*) ADS129X_data)[4*4+3] = 0;
  ((char*) ADS129X_data)[4*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[4*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[4*4+0] = SPI.transfer(0x00);
  // channel 5
  ((char*) ADS129X_data)[5*4+3] = 0;
  ((char*) ADS129X_data)[5*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[5*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[5*4+0] = SPI.transfer(0x00);
  // channel 6
  ((char*) ADS129X_data)[6*4+3] = 0;
  ((char*) ADS129X_data)[6*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[6*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[6*4+0] = SPI.transfer(0x00);
  /*
  // channel 7
  ((char*) ADS129X_data)[7*4+3] = 0;
  ((char*) ADS129X_data)[7*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[7*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[7*4+0] = SPI.transfer(0x00);
  // channel 8
  ((char*) ADS129X_data)[8*4+3] = 0;
  ((char*) ADS129X_data)[8*4+2] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[8*4+1] = SPI.transfer(0x00);
  ((char*) ADS129X_data)[8*4+0] = SPI.transfer(0x00);
  */
  digitalWrite(ADS129X_CS, HIGH);
  SPI.endTransaction();   
  ADS129X_newData = true;

  int val = comp_to_dec(ADS129X_data[1]);
  //val = val*conversion_factor;
  //float val_f = val/100000000;
  float Vref = 4.5; // Replace with the actual reference voltage value
  float Gain = 12.0; // Replace with the actual gain value
  float Voltage = static_cast<float>(val) * (2.0 * Vref / Gain) / static_cast<float>(1 << 24);
  float Microvolts = Voltage * 1000000.0;

  Serial.println(Microvolts, 4);
}
#endif

void WREG(byte _address, byte _value) {
    SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
    byte opcode1 = 0x40 | (_address & 0x1F); //001rrrrr; _RREG = 00100000 and _address = rrrrr
    digitalWrite(CS, LOW); //Low to communicate
    SPI.transfer(opcode1);
    SPI.transfer(0x00); // opcode2; only write one register
    SPI.transfer(_value);
    delayMicroseconds(2);
    digitalWrite(CS, HIGH); //Low to communicate
    SPI.endTransaction();
}


void WAKEUP() {
    SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
    digitalWrite(CS, LOW); //Low to communicate
    SPI.transfer(0x02);
    delayMicroseconds(2);
    digitalWrite(CS, HIGH); //High to end communication
    delayMicroseconds(2);  //must way at least 4 tCLK cycles before sending another command (Datasheet, pg. 38)
    SPI.endTransaction();
}


void RESET() {
  SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS, LOW);
  SPI.transfer(0x06);
  delayMicroseconds(2);
  digitalWrite(CS, HIGH);
  delay(10); //must wait 18 tCLK cycles to execute this command (Datasheet, pg. 38)
  SPI.endTransaction();
}

void START() {
  SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS, LOW);
  SPI.transfer(0x08);
  delayMicroseconds(2);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
  #ifndef ADS129X_POLLING
    attachInterrupt(DRDY, ADS129X_dataReadyISR, FALLING);
  #endif
}

void STOP() {
  #ifndef ADS129X_POLLING
    detachInterrupt(DRDY);
  #endif
  SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS, LOW);
  SPI.transfer(0x0A);
  delayMicroseconds(2);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
}

void SDATAC() {
  SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS, LOW);
  SPI.transfer(0x11); //SDATAC
  delayMicroseconds(2);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
}

void RDATAC() {
  SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS, LOW);
  SPI.transfer(0x10);
  delayMicroseconds(2);
  digitalWrite(CS, HIGH);
  delayMicroseconds(2); //must way at least 4 tCLK cycles before sending another command (Datasheet, pg. 39)
  SPI.endTransaction();
}

//ADS1299 specific library END
//#####################################################################################################


//#####################################################################################################
//utils START




//2's complement to decimal conversion
int comp_to_dec(int binVal){
  const int negative = (binVal & (1 << 23)) != 0;
  int nativeInt;
  if (negative)
    nativeInt = binVal | ~((1 << 24) - 1);
  else
    nativeInt = binVal;
  return nativeInt;
}




//utils END
//#####################################################################################################


void setup() {
  Serial.begin(2000000);

  while (!Serial);

  delayMicroseconds(100);
  SPI.begin();
  //pinMode(DRDY, INPUT_PULLUP);
  pinMode(DRDY, INPUT);
  pinMode(CS, OUTPUT);
  digitalWrite(CS, HIGH);
  pinMode(start_pin, OUTPUT);
  digitalWrite(start_pin, LOW);
  pinMode(n_pwdn_pin, OUTPUT);
  digitalWrite(n_pwdn_pin, HIGH);
  Serial.println("Pins are set");
  delay(100);
  RESET();
  delay(100); // delay for power-on-reset (Datasheet, pg. 48)
  // reset pulse
  RESET();
  delay(1); // Wait for 18 tCLKs AKA 9 microseconds, we use 1 millisec
  Serial.println("RESET SUCCESFULL");

  #ifndef ADS129X_POLLING
    Serial.println("ADS working in interrupt mode");
    ADS129X_CS = CS;
    ADS129X_newData = true;
  #endif

  SDATAC(); // device wakes up in RDATAC mode, so send stop signal
  WREG(ADS129X_REG_CONFIG1, 0b11110110); // enable 8kHz sample-rate
  WREG(ADS129X_REG_CONFIG2, 0b11010000); // enable 8kHz sample-rate
  WREG(ADS129X_REG_CONFIG3, 0b11101100);

  //just turn channel 1 on and the rest off.
  WREG(ADS129X_REG_CH1SET, 0b01011000);
  WREG(ADS129X_REG_CH2SET, 0b10000000);
  WREG(ADS129X_REG_CH3SET, 0b10000000);
  WREG(ADS129X_REG_CH4SET, 0b10000000);
  WREG(ADS129X_REG_CH5SET, 0b10000000);
  WREG(ADS129X_REG_CH6SET, 0b10000000);
  //WREG(ADS129X_REG_RLD_SENSP, 0x01);
  //WREG(ADS129X_REG_RLD_SENSN, 0x01);
  
  //
  delay(1);
  RDATAC();
  START();
  delay(100);

  //
  Serial.println("Stuff");

}

void loop() {
  long buffer[7];
  if (getData(buffer)) {
    int val = comp_to_dec(buffer[1]);
    float Vref = 4.5; // Replace with the actual reference voltage value
    float Gain = 12.0; // Replace with the actual gain value
    float Voltage = static_cast<float>(val) * (2.0 * Vref / Gain) / static_cast<float>(1 << 24);
    float Microvolts = Voltage * 1000000.0;
    Serial.println(Microvolts, 4);
  }
  delay(500);
}
