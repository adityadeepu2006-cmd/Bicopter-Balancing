#include <Wire.h>
#include <Servo.h>

Servo right_prop;
Servo left_prop;

int16_t Acc_rawX, Acc_rawY, Acc_rawZ, Gyr_rawX, Gyr_rawY, Gyr_rawZ;

float Acceleration_angle;
float Gyro_angle;
float Total_angle = 0;

float elapsedTime, time, timePrev;
float rad_to_deg = 180/3.141592654;

float PID, pwmLeft, pwmRight, error, previous_error;
float pid_p=0, pid_i=0, pid_d=0;

double kp=3;
double ki=0.01;
double kd=1;

double throttle=1300; 
float desired_angle = 0; 

void setup() {
  Wire.begin(); 
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);   
  Wire.write(0);      
  Wire.endTransmission(true);

  Serial.begin(250000);
  right_prop.attach(3); 
  left_prop.attach(9);  

  time = millis(); 

  left_prop.writeMicroseconds(1000); 
  right_prop.writeMicroseconds(1000);
  delay(7000); 

  Serial.println("ESC armed, balancing on X-axis only...");
}

void loop() {
  timePrev = time;  
  time = millis();  
  elapsedTime = (time - timePrev) / 1000.0; 
  
  Wire.beginTransmission(0x68);
  Wire.write(0x3B); 
  Wire.endTransmission(false);
  Wire.requestFrom(0x68,6,true); 
   
  Acc_rawX = Wire.read()<<8 | Wire.read(); 
  Acc_rawY = Wire.read()<<8 | Wire.read();
  Acc_rawZ = Wire.read()<<8 | Wire.read();

  Acceleration_angle = atan((Acc_rawY/16384.0) / 
                      sqrt(pow((Acc_rawX/16384.0),2) + pow((Acc_rawZ/16384.0),2))) * rad_to_deg +15;

  Wire.beginTransmission(0x68);
  Wire.write(0x43); 
  Wire.endTransmission(false);
  Wire.requestFrom(0x68,2,true);  
   
  Gyr_rawX = Wire.read()<<8 | Wire.read(); 
  Gyro_angle = Gyr_rawX / 131.0;  
  
  Total_angle = 0.98*(Total_angle + Gyro_angle*elapsedTime) + 0.02*Acceleration_angle;
  
  error = Total_angle - desired_angle;
  pid_p = kp * error;

  if(error > -3 && error < 3) { 
    pid_i += (ki * error);
  }

  pid_d = kd * ((error - previous_error) / elapsedTime);

  PID = pid_p + pid_i + pid_d;

  if(PID < -1000) PID = -1000;
  if(PID > 1000)  PID = 1000;

  pwmLeft  = throttle + PID;
  pwmRight = throttle - PID;

  if(pwmLeft < 1000)  pwmLeft = 1000;
  if(pwmLeft > 2000)  pwmLeft = 2000;
  if(pwmRight < 1000) pwmRight = 1000;
  if(pwmRight > 2000) pwmRight = 2000;

  left_prop.writeMicroseconds(pwmLeft);
  right_prop.writeMicroseconds(pwmRight);

  Serial.print("Angle: "); Serial.print(Total_angle, 2);
  Serial.print("  Error: "); Serial.print(error, 2);
  Serial.print("  PID: "); Serial.print(PID, 2);
  Serial.print("  Left: "); Serial.print(pwmLeft);
  Serial.print("  Right: "); Serial.println(pwmRight);

  previous_error = error; 
}  
