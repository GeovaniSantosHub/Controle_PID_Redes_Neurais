#define encoder_C1  2
#define encoder_C2  4
#define motor1      6
#define motor2      7
#define pwm_out     5
//#define pot         A0

volatile int contador = 0;
unsigned long previousMillis = 0;
long interval = 100; //milissegundos
int setpoint, pwm_value = 0;
float velocidade;

// Degraus de SETPOINT (em RPM)
int degrausSetpoint[] = {0, 100, 200, 300,400, 500, 0, 500, 400, 300, 200, 100, 0, 250, 100, 450, 460, 
470, 500, 299, 280, 270, 260, 250, 500, 328, 422, 300, 500, 0, 100, 200, 300, 400, 500, 0, 500, 400, 
300, 200, 100, 0, 250, 100, 450, 460, 470, 500, 299, 120, 110, 100, 90, 80, 50, 500, 328, 422, 300, 500, 0};
int totalDegraus = sizeof(degrausSetpoint) / sizeof(degrausSetpoint[0]);
unsigned long duracaoDegrau = 7000; 

int indiceDegrau = 0;
unsigned long inicioDegrau = 0;

//Variáveis para PID discreto
float cv, cv1, erro, erro1, erro2;
float Kp=1.2, Ki=8.38*Kp , Kd=0, Tm=0.1;

void setup() {
  Serial.begin(115200);
  //pinMode(pot, INPUT);
  pinMode(encoder_C1, INPUT);
  pinMode(encoder_C2, INPUT);
  pinMode(motor1, OUTPUT);
  pinMode(motor2, OUTPUT);
  pinMode(pwm_out, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(encoder_C1), count_pulses, CHANGE);
}

void loop() {
  unsigned long currentMillis = millis();

  // Atualizar setpoint automaticamente
  if (millis() - inicioDegrau >= duracaoDegrau) {
      indiceDegrau++;

      if (indiceDegrau >= totalDegraus) {
          indiceDegrau = totalDegraus - 1; // Mantém no último degrau
      }
      inicioDegrau = millis();
  }

  setpoint = degrausSetpoint[indiceDegrau];

  // Executa a cada 100 ms
  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;

    // CÁLCULO DA VELOCIDADE
    velocidade = 10.0 * contador * (60.0 / (11.0 * 34.0)); // RPM
    contador = 0;

    // CÁLCULO DO SETPOINT
    //setpoint = analogRead(pot)*(500/1023.0); // Até 500RPM
    erro = setpoint - velocidade;

    //PID DISCRETO
    cv = cv1 + (Kp + Kd/Tm)*erro +
              (-Kp + Ki*Tm - 2*Kd/Tm)*erro1 +
              (Kd/Tm)*erro2;

    cv1 = cv;
    erro2 = erro1;
    erro1 = erro;

    // SATURAÇÃO
    if (cv > 1023) cv = 1023;
    if (cv < 0)    cv = 0;
   
    pwm_value = map(cv, 0, 1023, 0, 255);

    // CONTROLE DO MOTOR (APENAS UM SENTIDO)
    digitalWrite(motor1, LOW);
    digitalWrite(motor2, HIGH);
    analogWrite(pwm_out, pwm_value);

    // ----- ENVIO SERIAL -----
    Serial.print(currentMillis);
    Serial.print(",");
    Serial.print(setpoint);
    Serial.print(",");
    Serial.print(velocidade);
    Serial.print(",");
    Serial.print(erro);
    Serial.print(",");
    Serial.println(pwm_value);
  }
}

void count_pulses() {
  contador++;
}
