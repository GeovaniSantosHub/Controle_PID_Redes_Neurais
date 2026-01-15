#define encoder_A  17
#define encoder_B  16
#define motor1      35
#define motor2      32 //sem uso já que o motor gira apenas em um sentido
#define pwm_out     34
#define pot         33

volatile int contador = 0;
unsigned long previousMillis = 0;
long interval = 100;
int setpoint = 300, pwm_value = 0;
float velocidade;

//Variáveis para PID discreto
float cv, cv1, erro, erro1, erro2;
float Kp=1.2, Ki=8.38*Kp , Kd=0, Tm=0.1;

void setup() {
  Serial.begin(115200);
  pinMode(pot, INPUT);
  pinMode(encoder_A, INPUT);
  pinMode(encoder_B, INPUT);
  pinMode(motor1, OUTPUT);
  pinMode(motor2, OUTPUT);
  pinMode(pwm_out, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(encoder_A), count_pulses, CHANGE);
}

void loop() {
  unsigned long currentMillis = millis();

  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;
    velocidade = 10.0 * contador * (60.0 / (11.0 * 34.0)); // RPM
    contador = 0;
  }

  //setpoint = analogRead(pot)*(545/1023.0); // Até 545RPM
  erro = setpoint - velocidade;

  //Equação PID discreto
  cv = cv1 + (Kp + Kd/Tm)*erro + (-Kp + Ki*Tm - 2*Kd/Tm)*erro1 + (Kd/Tm)*erro2;
  cv1=cv;
  erro2 = erro1;
  erro1 = erro;

  digitalWrite(motor1, LOW);                //Desliga bit de controle motor1
  digitalWrite(motor2, HIGH);               //Liga bit de controle motor2

 //Saturar a saída PWM
if (cv > 1023) cv = 1023;
if (cv < 0)    cv = 0;
   
  pwm_value = map(cv, 0, 1023, 0, 255);  //normaliza valor do pwm de acordo com potenciômetro
  analogWrite(pwm_out, pwm_value);   

  //Serial.print("Setpoint: ");
  Serial.print(setpoint);
  Serial.print(",");
  Serial.print(velocidade);
  Serial.print(",");
  Serial.println(pwm_value);
  delay(100);
}

void count_pulses() {
  contador++;
}
