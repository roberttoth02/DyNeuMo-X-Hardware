//#####################################################################################################
//TF headers
#include <Filters.h>
#include <AH/Timing/MillisMicrosTimer.hpp>
#include <Filters/Butterworth.hpp>

int prev_time = 0;
int new_time = 0;



//ADS1299 specific library START
#include <SPI.h>
#include <SD.h>
//#include <TimerOne.h>

const unsigned long interval = 1;

const int chipSelect = BUILTIN_SDCARD;

const int ADS_DRDY = 9;
const int ADS_CS = 10;
int DRDY = 9;
int CS = 10;
int count_sample = 0;
bool SD_Ready = false;

//filtering and coeeffs
float sos_filter_BP_beta(float xk,float beta_bk0[3][3], float beta_ak0[3][2], float beta_gk[3]) {
    static float xkv[3][3], ykv[3][3];
    static float filtered_data = 0;
    filtered_data = xk;
    for (uint8_t i = 0; i < 3; i++)
    {
      xkv[i][0] = xkv[i][1]; xkv[i][1] = xkv[i][2]; // shift past input samples in input buffer xkv
      xkv[i][2] = filtered_data * beta_gk[i];
      ykv[i][0] = ykv[i][1]; ykv[i][1] = ykv[i][2]; // shift past output samples in output buffer ykv
      ykv[i][2] =   (beta_bk0[i][2] * xkv[i][0] + beta_bk0[i][1] * xkv[i][1] + beta_bk0[i][0]* xkv[i][2])
             - (beta_ak0[i][1] * ykv[i][0] + beta_ak0[i][0] * ykv[i][1]);
      filtered_data = ykv[i][2];

    }
    return filtered_data;
}


float sos_filter_BP_beta2(float xk,float beta_bk0[3][3], float beta_ak0[3][2], float beta_gk[3]) {
    static float xkv2[3][3], ykv2[3][3];
    static float filtered_data2 = 0;
    filtered_data2 = xk;
    for (uint8_t i = 0; i < 3; i++)
    {
      xkv2[i][0] = xkv2[i][1]; xkv2[i][1] = xkv2[i][2]; // shift past input samples in input buffer xkv
      xkv2[i][2] = filtered_data2 * beta_gk[i];
      ykv2[i][0] = ykv2[i][1]; ykv2[i][1] = ykv2[i][2]; // shift past output samples in output buffer ykv
      ykv2[i][2] =   (beta_bk0[i][2] * xkv2[i][0] + beta_bk0[i][1] * xkv2[i][1] + beta_bk0[i][0]* xkv2[i][2])
             - (beta_ak0[i][1] * ykv2[i][0] + beta_ak0[i][0] * ykv2[i][1]);
      filtered_data2 = ykv2[i][2];

    }
    return filtered_data2;
}

float sos_filter_notch(float xk2, float beta_bk02[3][3], float beta_ak02[3][2], float beta_gk2[3]) {
    static float xkv2[3][3] = {0};
    static float ykv2[3][3] = {0};
    static float filtered_data2 = 0;
    filtered_data2 = xk2;

    for (uint8_t i = 0; i < 3; i++) {
        xkv2[i][0] = xkv2[i][1];
        xkv2[i][1] = xkv2[i][2];
        xkv2[i][2] = filtered_data2 * beta_gk2[i];

        ykv2[i][0] = ykv2[i][1];
        ykv2[i][1] = ykv2[i][2];

        ykv2[i][2] = (beta_bk02[i][2] * xkv2[i][0] + beta_bk02[i][1] * xkv2[i][1] + beta_bk02[i][0] * xkv2[i][2])
                    - (beta_ak02[i][1] * ykv2[i][0] + beta_ak02[i][0] * ykv2[i][1]);

        filtered_data2 = ykv2[i][2];
    }

    return filtered_data2;
}


//BP for 0,5-40 @250Hz FS
  static float beta_gk[3] = {0.39982426571409457327632708256714977324  ,0.39982426571409457327632708256714977324  ,0.351323534980794660587122280048788525164 };
  static float beta_bk0[3][3] = {{1,0,-1},{1,0,-1},{1,0,-1}};
  static float beta_ak0[3][2] = {{-1.987500364592958090881325006193947046995,  0.987659053494226002456457536027301102877},{-0.763667207253357571694607486278982833028,  0.414796683265881094282434560227557085454},{-1.288421005399829954995993830380029976368,  0.297352930038410789848057902418076992035 }};


float notch_bk0[3][3] = {
  {1.0, -2.0, 1.0},
  {1.0, -2.0, 1.0},
  {1.0, -2.0, 1.0}
};

float notch_ak0[3][2] = {
  {-1.96473257, 0.96573376},
  {-1.98486545, 0.98592099},
  {-1.98140906, 0.98245985}
};

float notch_gk[3] = {
  0.98643123,
  0.99210758,
  0.98769263
};

//#define ADS129X_POLLING

#ifndef ADS129X_POLLING
int ADS129X_CS;
long ADS129X_data[2];
boolean ADS129X_newData;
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
int len_resample = 3;
static int resample_count = 2;
float dynamic_eeg_buff[3000];
float static_eeg_buff[3000];
float resample_buff[3];
float conversion_factor = (2*4.5/24)/(std::pow(2, 24))*100000;


void append(float* arr, float val, int len){
  //len of arr is always 3000
  for(int i=0;i<len-1;i++){
    arr[i] = arr[i+1];
  }
  arr[len-1] = val;
}


boolean getData(long *buffer) {
#ifndef ADS129X_POLLING
    if (ADS129X_newData) {
        ADS129X_newData = false;
        for (int i = 0; i < 9; i++) {
            buffer[i] = ADS129X_data[i];
        }
        return true;
    }
    return false;
#else
    if (digitalRead(DRDY) == LOW) {
        SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));             
        digitalWrite(CS, LOW);
        for(int i = 0; i<9; i++){
            long dataPacket = 0;
            for(int j = 0; j<3; j++){
                byte dataByte = SPI.transfer(0x00);
                dataPacket = (dataPacket<<8) | dataByte;
            }
            buffer[i] = dataPacket;
        }
        digitalWrite(CS, HIGH);
        SPI.endTransaction();        
        return true;
    }
    return false;
#endif
}



#ifndef ADS129X_POLLING
/**
 * Interrupt that gets called when DRDY goes HIGH.
 * Transfers data and sets a flag.
 */
void ADS129X_dataReadyISR() {
    static int prev_t = 0;
    int delta_t = 0;
    int new_t = 0;
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));     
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
    digitalWrite(ADS129X_CS, HIGH);
    SPI.endTransaction();   
    ADS129X_newData = true;
    SD_Ready = true;
    count_sample++;
    if(count_sample == resample_count){
    count_sample = 0;
    }
    int val = comp_to_dec(ADS129X_data[1]);
    //val = val*conversion_factor;
    //float val_f = val/100000000;
    float Vref = 4.5;  // Replace with the actual reference voltage value
    float Gain = 12.0;  // Replace with the actual gain value
    float Voltage = static_cast<float>(val) * (2.0 * Vref / Gain) / static_cast<float>(1 << 24);
    float Microvolts = Voltage * 1000000.0;
//    float beta_data = sos_filter_BP_beta(Microvolts,beta_bk0, beta_ak0, beta_gk);
//    //beta_data = sos_filter_BP_beta(beta_data,beta_bk0, beta_ak0, beta_gk);
//    float notched = mains_notch(beta_data);
    //notched = sos_filter_notch(notched, notch_bk0, notch_ak0, notch_gk);
    //float beta_data2 = sos_filter_BP_beta2(beta_data,beta_bk0, beta_ak0, beta_gk);

    Serial.println(filter2(filter1(Microvolts)), 4);
    
}
#endif

void WREG(byte _address, byte _value) {
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));     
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
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1)); 
    digitalWrite(CS, LOW); //Low to communicate
    SPI.transfer(0x02);
    delayMicroseconds(2);
    digitalWrite(CS, HIGH); //High to end communication
    delayMicroseconds(2);  //must way at least 4 tCLK cycles before sending another command (Datasheet, pg. 38)
    SPI.endTransaction();
}


void RESET() {
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));     
    digitalWrite(CS, LOW);
    SPI.transfer(0x06);
    delayMicroseconds(2);
    digitalWrite(CS, HIGH);
    delay(10); //must wait 18 tCLK cycles to execute this command (Datasheet, pg. 38)
    SPI.endTransaction();    
}

void START() {
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));     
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
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1)); 
    digitalWrite(CS, LOW);
    SPI.transfer(0x0A);
    delayMicroseconds(2);
    digitalWrite(CS, HIGH);
    SPI.endTransaction();
}

void SDATAC() {
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));     
    digitalWrite(CS, LOW);
    SPI.transfer(0x11); //SDATAC
    delayMicroseconds(2);
    digitalWrite(CS, HIGH);
    SPI.endTransaction();    
}

void RDATAC() {
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));     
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
  // put your setup code here, to run once:
Serial.begin(2000000);

while (!Serial) {
  ; // wait for serial port to connect.
}



delayMicroseconds(100);
SPI.begin();
pinMode(DRDY, INPUT_PULLUP);
pinMode(CS, OUTPUT);
digitalWrite(CS, HIGH);
Serial.println("Pins are set");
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
//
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

  
}

// Sampling frequency
const double f_s = 250; // Hz
// Notch frequency (-∞ dB)
const double f_c = 50; // Hz
// Normalized notch frequency
const double f_n = 2 * f_c / f_s;

// Very simple Finite Impulse Response notch filter
auto filter1 = simpleNotchFIR(f_n);     // fundamental
auto filter2 = simpleNotchFIR(2 * f_n); // second harmonic

float x = 0;
int8_t x_quantized = 0;





void loop() {
  int i=0;
  long buffer[9];
  if (getData(buffer)) {
  }

}
