#include <Servo.h>


#define trigPin 9 //ESP 8266 D7 (GPIO 13) ESP 32 GPIO 16
#define echoPin 10 // ESP 8266 D8 (GPIO 15) ESP 32 GPIO 17
#define red_led 4 // esp 8266 D2 GPIO 4
#define green_led 5 // esp 8266 D1 GPIO 5
#define Buzzer 6 // esp 8266 D6 GPIO 12 ESP 32 GPIO 19



long duration;
int distance;

Servo s1;

unsigned long lastToggle = 0;
bool alertState = false;

void setup() {

  
  
  Serial.begin(9600);
  pinMode(trigPin,OUTPUT);
  pinMode(echoPin,INPUT);
  pinMode(red_led,OUTPUT);
  pinMode(green_led,OUTPUT);
  pinMode(Buzzer,OUTPUT);

  s1.attach(3); // esp 8266 D4 esp 32 pin 13
}

void loop()
{
    for(int i=10;i<=180;i++){           
    s1.write(i);
    delay(30);
    distance = calDist();

    Serial.print(i);                      // Sends the current degree into the Serial Port
    Serial.print(",");                   // Sends addition character right next to the previous value needed for parsing in Python
    Serial.println(distance);              // Sends the distance value with a newline for Python serial reading
      }

    for(int i=180;i>10;i--){  
    s1.write(i);
    delay(30);
    distance = calDist();
    Serial.print(i);
    Serial.print(",");
    Serial.println(distance);
    
    }

}

int calDist()
{
   digitalWrite(trigPin, LOW);
   delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW); 
  duration = pulseIn(echoPin, HIGH);
  distance= duration*0.034/2;                               

  

if (distance <= 15){
  digitalWrite(green_led, LOW);

  int d = constrain(distance, 10, 15);
  int interval = map(d, 10, 15, 50, 450); // Faster tick/beep as it gets closer to 10 cm

  if (millis() - lastToggle >= (unsigned long)interval){
    lastToggle = millis();
    alertState = !alertState;
    digitalWrite(red_led, alertState ? HIGH : LOW);
    digitalWrite(Buzzer, alertState ? HIGH : LOW);
  }
}
else{
  alertState = false;
  digitalWrite(red_led, LOW);
  digitalWrite(green_led, HIGH);
  digitalWrite(Buzzer, LOW);
}
return distance;
}