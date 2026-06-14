#include <avr/io.h>

unsigned long previousMillis_LDR = 0;
unsigned long previousMillis_PID = 0;
unsigned long previousMillis_LED = 0;
unsigned long previousMillis_UART = 0;

//angle variables
float sun_angle = 0.0;
float current_panel_angle = 0.0;

//PID variables
float previous_error = 0.0;
float error_integral = 0.0;
float pid_output = 0.0;
//PID tuning constants
float Kp = 3.328; // tuned values exported from simulink
float Ki = 0.767;
float Kd = 2.050;

void setup(){

  Serial.begin(9600);

  //enable ADC and prescaler 128
  ADCSRA = (1 << ADEN)|(1 << ADPS2)|(1 << ADPS1)|(1 << ADPS0); 

  setup_motor_pwm(); // call the motor 
  // SET Pin 2 and 3 as output
  DDRD |= (1 << PD2) | (1 << PD3); // PD2 = PIN 2 , PD3 = PIN 3 

  }

  int readADC(int channel)
  {
    ADMUX = (1 << REFS0) | channel; // set reference AVCC = 5v and choose pin A(channel)

    ADCSRA |= (1 << ADSC); //start conversation

    while( ADCSRA & (1 << ADSC));  // wait until the conversation finishes 

    return ADC; //returns value 0-1023

  }
  float getResistance(int adcValue)
  {
    if(adcValue <= 0) return 1000000.0;

    float fixedResistor = 10000.0;
    return fixedResistor * (1023.0 - adcValue) / adcValue;
  }

  void setup_motor_pwm(){

    DDRB |= (1 << PB1) | (1 << PB2); // PB1 = D9 AND PB2 = D10 as output pins

    // Configure Timer1 for 10-bit Fast PWM Mode
    TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11) | (1 << WGM10);
    TCCR1B = (1 << WGM12) | (1 << CS11); // CS11 gives a smooth 2khz motor feq

    // Initialize motor at zero speed
    // these are used to determine duty cycle 
    OCR1A = 0; // for D9 PWM
    OCR1B = 0; // for D10 PWM
  }

  void drive_motor(int speed) {
    //Limit speed to ( 1023 or -1023)
    if (speed > 1023) speed = 1023;
    if (speed < -1023) speed = -1023;

    if(speed > 0) {
      OCR1B = 0;
      OCR1A = speed; // pwm to positive pin
    }
    else if(speed < 0){
      OCR1A = 0;
      OCR1B = -speed; // pwm to negative pin
    }
    else{
      OCR1A = 0;
      OCR1B = 0;  //stop
    }
  }

void loop(){
   unsigned long currentMillis = millis();
  //## Read LDRs and Calculate Theta ##//

   if(currentMillis - previousMillis_LDR >= 50 ){ // 1000/ 20 Hz = 50ms for ldr control
    previousMillis_LDR = currentMillis;
   

    int adc0 = readADC(0); //A0
    int adc2 = readADC(2); //A2

    float r1 = getResistance(adc0);
    float r2 = getResistance(adc2);
    //CALCULATE THETA
    float numerator = 70.0 * (r1 - r2) * 10000.0;
    float denominator = (2.0 * r1 * r2) + ((r1 + r2) * 10000.0);
    
    if (denominator != 0) {
      sun_angle = numerator / denominator;
    }
    int adc_feedback = readADC(4);// read motor pin A4

    current_panel_angle = -70.0 + ((140.0 * adc_feedback) / 1023.0); // map 0-1023 to -70 to 70
   }

  
  //## PID Motor Control ##//
    if(currentMillis - previousMillis_PID >= 10){ // 1000/10Hz = 10ms for PID control
      previousMillis_PID = currentMillis;
      
      //1.Calculate error
      float error = sun_angle - current_panel_angle;
      //2.Calculate integral / accumulate error over time
      error_integral = error_integral + (error * 0.01); //dt = 10ms = 0.01
      //3. Calculate derivative / rate of change of error
      float error_derivative = (error - previous_error) / 0.01;
      //4.final pid output
      pid_output = (Kp * error) + (Ki * error_integral) + (Kd * error_derivative);

      drive_motor((int)pid_output); // pwm should be in int

      previous_error = error;

    }
    //## LED Error indicator ##//

  if(currentMillis - previousMillis_LED >= 250){ // 1000/4Hz = 250ms
    previousMillis_LED = currentMillis;

    //absolute error
    float tracking_error = sun_angle - current_panel_angle;
    float abs_error = abs(tracking_error);
    
    //PORTD manipulation
    if (abs_error < 5.0) {
      // Error < 5 : State 3 (Binary 11) -> 4 LEDs Glow
      PORTD |= (1 << PD2) | (1 << PD3); 
    } 
    else if (abs_error < 10.0) {
      // Error < 10: State 2 (Binary 10) -> 3 LEDs Glow
      PORTD |= (1 << PD3);
      PORTD &= ~(1 << PD2);
    } 
    else if (abs_error < 15.0) {
      // Error < 15: State 1 (Binary 01) -> 2 LEDs Glow
      PORTD |= (1 << PD2);
      PORTD &= ~(1 << PD3);
    } 
    else {
      // Error >= 15: State 0 (Binary 00) -> 1 LED Glows
      PORTD &= ~((1 << PD2) | (1 << PD3));
    }
  }
  //## Serial Monitor Telemetry ##// 
  if(currentMillis - previousMillis_UART >= 1000){ // 1Hz = 1000ms
    previousMillis_UART = currentMillis;
    
    float tracking_error = sun_angle - current_panel_angle;

    Serial.print("Sun Angle: ");
    Serial.print(sun_angle);
    Serial.print(" deg | Panel: ");
    Serial.print(current_panel_angle);
    Serial.print(" deg | Error: ");
    Serial.println(tracking_error);

  }
}
