#include <Stepper.h>
#include <math.h>
#include <Wire.h>
#define addr 0x0C
#define E_Value 2.71828

const int stepsPerRevolution = 2048;
Stepper myStepper = Stepper(stepsPerRevolution, 4, 12, 2, 13);

int pwmPin1 = 5; // PWM output pin for motor 1
int dirPin1 = 8; // direction output pin for motor 1
//int hall_pin = A3;
int raw_hall = 0;
float hall_posn = 0;
int move_speed = 0;

int hall_pin = A3; // input pin for FSR sensor

int updatedPos = 0;     // keeps track of the latest updated value of the MR sensor reading
int rawPos = 0;         // current raw reading from MR sensor
int lastRawPos = 0;     // last raw reading from MR sensor
int lastLastRawPos = 0; // last last raw reading from MR sensor
int flipNumber = 0;     // keeps track of the number of flips over the 180deg mark
int tempOffset = 0;
int rawDiff = 0;
int lastRawDiff = 0;
int rawOffset = 0;
int lastRawOffset = 0;
const int flipThresh = 700;  // threshold to determine whether or not a flip over the 180 degree mark occurred
boolean flipped = false;
double OFFSET = 980;
double OFFSET_NEG = 15;
int deg = 0;
int hall_map = 0;

double force1 = 0;                 // Force at the handle
double Tp1 = 0;                   // Torque of the motor pulley
double duty1 = 0;                 // Duty cylce (between 0 and 255)
unsigned int output1 = 0;         // Output command to the motor

int16_t x;
int16_t y;
int16_t z;
float scale = 1;
float angle_past = 0;
float angle = 0;
float angle_filt = 0;
float ang_dif = 0;
float bearing = 0;

char mode = 'm';
char past_mode = 'm';

float heading = 0;
int step_num = 0;
float step_res = (2*PI/2048);
int yes_count = 0;
float first_mag = 0;

void setup() {
  // put your setup code here, to run once:
  Wire.begin();                                 
  Serial.begin(115200);                          
  setup_mag_registers();
  pinMode(hall_pin, INPUT);
  lastLastRawPos = analogRead(hall_pin);
  lastRawPos = analogRead(hall_pin);
  flipNumber = 0;
  angular_posn();
  first_mag = bearing;
  randomSeed(analogRead(A0));
  heading = get_head();
  Serial.print("looking for ");
  Serial.println(heading*180/PI);
}

void loop() {
  // put your main code here, to run repeatedly:
  if(Serial.available()){
    Serial.println("we're in");  
    char inChar = Serial.read();
    if(inChar == 'r'){
      mode = 'r';  
    }
    else if(inChar == 't'){
      mode = 't';
    }
    else if(inChar == 's'){
      mode = 's';
    }
  }
  if(mode =='n'){
    heading = get_head();
    mode = past_mode;
    yes_count = 0;
    Serial.print("looking for ");
    Serial.println(heading*180/PI);
  }
  else if(mode == 'r'){
      while(yes_count <= 2000){      
        unsigned long now = millis();
        while (millis() - now <= 500){
          angular_posn();
          ang_dif = diff_calc(heading, angle_filt);
          
          force1 = .6;
          motor_run(force1);

          move_speed = 2*step_setting();
          
          if(move_speed < 1  && move_speed > -1){
            move_speed= (ang_dif/abs(ang_dif));
          }

          if(ang_dif*180/PI >= 15){
            yes_count = 0;
            myStepper.setSpeed(abs(move_speed));
            myStepper.step(-1);
          }
          else if(ang_dif*180/PI <= -15){
            yes_count = 0;
            
            myStepper.setSpeed(abs(move_speed));
            myStepper.step(1);
          }
          else{
            yes_count += 1;
          }
        }
        Serial.print(angle_filt*180/PI);
        Serial.print(", ");
        Serial.print(ang_dif*180/PI);
        Serial.print(", ");
        Serial.print(move_speed*180/PI);
        Serial.print(", ");
        Serial.println(yes_count);
      }
    force1 = 0;
    motor_run(force1);
    mode = 'n';
    past_mode = 'r';
    
    }
  else if(mode == 't'){
    while(yes_count <= 2000){      
      unsigned long now = millis();
      while (millis() - now <= 500){
      angular_posn();
      ang_dif = diff_calc(heading, angle_filt);

      move_speed = 2*step_setting();

      if(move_speed < 1  && move_speed > -1){
        move_speed = (ang_dif/abs(ang_dif));
      }


      if(ang_dif*180/PI >= 15){
        yes_count = 0;
        
        myStepper.setSpeed(abs(move_speed));
        myStepper.step(-1);
      }
      else if(ang_dif*180/PI <= -15){
        yes_count = 0;
        myStepper.setSpeed(abs(move_speed));
        myStepper.step(1);
      }
      else{
        yes_count += 1;
      
      }
      }
      Serial.print(angle_filt*180/PI);
      Serial.print(", ");
      Serial.print(ang_dif*180/PI);
      Serial.print(", ");
      Serial.print(move_speed*180/PI);
      Serial.print(", ");
      Serial.println(yes_count);
      
    }
    mode = 'n';
    past_mode = 't';
    
  }
  else if(mode == 's'){
    force1 = 0;
    while(yes_count <= 2000){      
      unsigned long now = millis();
      while (millis() - now <= 500){
      angular_posn();
      ang_dif = diff_calc(heading, angle_filt);
      
      if((ang_dif >= (10*PI)/180 || ang_dif <= -(10*PI)/180)){
        yes_count = 0;
      }
      else{
        yes_count += 1;
     
      }
    }
      Serial.print(angle_filt*180/PI);
      Serial.print(", ");
      Serial.print(ang_dif*180/PI);
      Serial.print(", ");
      Serial.println(yes_count);
      
    }
    mode = 'n';
  }
    
}


void setPwmFrequency(int pin, int divisor) {
  byte mode;
  if(pin == 5 || pin == 6 || pin == 9 || pin == 10) {
    switch(divisor) {
      case 1: mode = 0x01; break;
      case 8: mode = 0x02; break;
      case 64: mode = 0x03; break;
      case 256: mode = 0x04; break;
      case 1024: mode = 0x05; break;
      default: return;
    }
    if(pin == 5 || pin == 6) {
      TCCR0B = TCCR0B & 0b11111000 | mode;
    } else {
      TCCR1B = TCCR1B & 0b11111000 | mode;
    }
  } else if(pin == 3 || pin == 11) {
    switch(divisor) {
      case 1: mode = 0x01; break;
      case 8: mode = 0x02; break;
      case 32: mode = 0x03; break;
      case 64: mode = 0x04; break;
      case 128: mode = 0x05; break;
      case 256: mode = 0x06; break;
      case 1024: mode = 0x7; break;
      default: return;
    }
    TCCR2B = TCCR2B & 0b11111000 | mode;
  }
}

void setup_mag_registers() {
  Wire.beginTransmission(addr); // Set up the registers
  Wire.write(0x1B);
  Wire.write(0x98); //0x9A
  Wire.endTransmission();
  Wire.beginTransmission(addr); 
  Wire.write(0x1C);
  Wire.write(0x0C);
  Wire.endTransmission();
  Wire.beginTransmission(addr);
  Wire.write(0x1E);
  Wire.write(0x90);
  Wire.endTransmission();
}


void angular_posn(){
  read_mag_data();                                                //Read the raw acc and gyro data from the MPU-6050
  
  angle = bearing;
  angle_filt = .9*angle_past + .1*angle;
  
  angle_past = angle;
}

void read_mag_data() {                   //Subroutine for reading the raw gyro and accelerometer data
  Wire.beginTransmission(addr); 
  Wire.write(0x10);
  Wire.endTransmission();
  Wire.requestFrom(addr, 6);

  if (6 <= Wire.available()) {
    x = Wire.read(); x |= Wire.read()<<8; x=x*scale;
    y = Wire.read(); y |= Wire.read()<<8; y=y*scale;
    z = Wire.read(); z |= Wire.read()<<8; z=z*scale;
 } 
  bearing=(atan2(z,y));
  if (bearing < 0)  { bearing = 2*PI + bearing; }
  
}

void motor_run(double force_a){
  Tp1 = force1/100;

  if(force1 > 0) { 
    digitalWrite(dirPin1, LOW);
  } 
  else{
  digitalWrite(dirPin1, HIGH);
  }
  duty1 = sqrt(abs(Tp1)/0.03);
  // Make sure the duty cycle is between 0 and 100%
  if (duty1 > 1){            
    duty1 = 1;
  } 
  else if (duty1 < 0){ 
    duty1 = 0;
  }  
  output1 = (int)(duty1* 255);   // convert duty cycle to output signal
  analogWrite(pwmPin1,output1);
}

float diff_calc(float desired, float current){
  float difference = desired - current;
  if(difference >= PI){
    difference -= 2*PI;
  }
  else if(difference <= -PI){
    difference += 2*PI;
  }
  return difference;
}

float get_head(){
  float head = 2*PI*random(0,100)/100;
  return head;
}

int step_setting(){
  rawPos = analogRead(hall_pin);  //current raw position from MR sensor

  // Calculate differences between subsequent MR sensor readings
  rawDiff = rawPos - lastRawPos;          //difference btwn current raw position and last raw position
  lastRawDiff = rawPos - lastLastRawPos;  //difference btwn current raw position and last last raw position
  rawOffset = abs(rawDiff);
  lastRawOffset = abs(lastRawDiff);
  
  // Update position record-keeping vairables
  lastLastRawPos = lastRawPos;
  lastRawPos = rawPos;
  
  // Keep track of flips over 180 degrees
  if((lastRawOffset > flipThresh) && (!flipped)) { // enter this anytime the last offset is greater than the flip threshold AND it has not just flipped
    if(lastRawDiff > 0) {        // check to see which direction the drive wheel was turning
      flipNumber--;              // cw rotation 
    } else {                     // if(rawDiff < 0)
      flipNumber++;              // ccw rotation
    }
    flipped = true;            // set boolean so that the next time through the loop won't trigger a flip
  } else {                        // anytime no flip has occurred
    flipped = false;
  }
   updatedPos = rawPos + flipNumber*OFFSET; // need to update pos based on what most recent offset is 
   updatedPos = updatedPos % (2*flipThresh);
   if (updatedPos < 0) {
    updatedPos = updatedPos + 2*flipThresh;
   }

  deg = map(updatedPos, 0, 2*flipThresh, 0, 2*PI);
  deg -= first_mag;
  return deg;
}
