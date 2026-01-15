
#define encoder_C1  2
#define encoder_C2  4
#define pwm_out     5
#define motor1      6
#define motor2      7
#define pot         A0

volatile long pulse_number = 0;
byte Encoder_C1Last;
boolean direction_m;

//Variáveis do método do relé
float velocidade = 0.0;
float setpoint = 200.0;         // RPM alvo para oscilar
int relayAmp = 120;             // intensidade PWM
unsigned long lastMillis = 0;
const unsigned long Ts = 100;   // intervalo de amostragem (ms)

bool relayHigh = true;       // estado atual do "relé" (direção 1 ou -1)
float lastVel = 0.0;

// Detecção de cruzamentos
unsigned long t_up[5]; // tempos (micros) de up-crossings
float peak[5];         // picos (máximos) registrados
float valley[5];       // vales (mínimos)
int idx = 0;           // índice de ciclo

// Controle de tempo de teste
unsigned long startMillis;

void setup() {
  Serial.begin(115200);
  pinMode(pot, INPUT);
  pinMode(encoder_C1, INPUT);
  pinMode(encoder_C2, INPUT);
  pinMode(motor1, OUTPUT);
  pinMode(motor2, OUTPUT);
  pinMode(pwm_out, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(encoder_C1), count_pulses, CHANGE);

  Serial.println("Método do Relé - Iniciado");

  // Partida inicial (motor gira em um sentido fixo para gerar os primeiros pulsos)
  relayHigh = true;
  digitalWrite(motor1, LOW);
  digitalWrite(motor2, HIGH);
  analogWrite(pwm_out, relayAmp);

  startMillis = millis();
}

void loop() {
  if (millis() - lastMillis >= Ts) {
    lastMillis = millis();

    // Cálculo de velocidade (RPM)
    velocidade = (pulse_number * (60.0 / (11.0 * 34.0))) * (1000.0 / Ts); 
    pulse_number = 0;

    // Controle tipo relé 
    if (relayHigh && velocidade > setpoint) { // se estava em HIGH e passou o setpoint
      // Inverte sentido quando passar do setpoint
      relayHigh = false;
      digitalWrite(motor1, HIGH);
      digitalWrite(motor2, LOW);
      analogWrite(pwm_out, relayAmp);
      Serial.println("CROSS_DOWN");
      peak[idx] = velocidade;
    }
    else if (!relayHigh && velocidade < setpoint) {
      // Volta o sentido quando ficar abaixo do setpoint
      relayHigh = true;
      digitalWrite(motor1, LOW);
      digitalWrite(motor2, HIGH);
      analogWrite(pwm_out, relayAmp);
      Serial.println("CROSS_UP");
      valley[idx] = velocidade;
      t_up[idx] = micros();
      idx++;
    }

    Serial.print("VEL,");
    Serial.println(velocidade);

    // Finalização automática após 4 ciclos 
    if (idx >= 4) {
      stopMotor();
      calculatePID();
      while (true); // trava o programa após o autotune
    }

    // Timeout de segurança
    if (millis() - startMillis > 60000) {
      Serial.println("AUTOTUNE TIMEOUT");
      stopMotor();
      while (true);
    }
  }
}

// Cálculo dos parâmetros PID ---
void calculatePID() {
  Serial.println("=== AUTOTUNE CONCLUÍDO ===");

  // Calcular período Tu médio
  double Tu_sum = 0;
  int valid = 0;
  for (int i = 1; i < 4; i++) {
    if (t_up[i] > 0 && t_up[i - 1] > 0) {
      double Tu = (t_up[i] - t_up[i - 1]) / 1e6;
      Tu_sum += Tu;
      valid++;
    }
  }
  double Tu = (valid > 0) ? (Tu_sum / valid) : 0;

  // Calcular amplitude média
  double a_sum = 0;
  for (int i = 0; i < 4; i++) {
    if (peak[i] > 0 && valley[i] > 0) {
      a_sum += (peak[i] - valley[i]) / 2.0;
    }
  }
  double a = a_sum / 4.0;

  Serial.print("Amplitude a = "); Serial.println(a, 2);
  Serial.print("Período Tu = "); Serial.println(Tu, 3);

  if (a <= 0 || Tu <= 0) {
    Serial.println("Erro: dados inválidos (sem oscilação detectada).");
    return;
  }

  // Ziegler–Nichols
  double Ku = (4.0 * relayAmp) / (3.14159 * a);
  double Kp = 0.6 * Ku;
  double Ti = Tu / 2.0;
  double Td = Tu / 8.0;
  double Ki = (Ti > 0) ? (Kp / Ti) : 0;
  double Kd = Kp * Td;

  Serial.println("--- PARÂMETROS PID ---");
  Serial.print("Ku = "); Serial.println(Ku, 3);
  Serial.print("Kp = "); Serial.println(Kp, 3);
  Serial.print("Ki = "); Serial.println(Ki, 3);
  Serial.print("Kd = "); Serial.println(Kd, 3);
}

// Parada do motor 
void stopMotor() {
  digitalWrite(motor1, LOW);
  digitalWrite(motor2, LOW);
  analogWrite(pwm_out, 0);
  Serial.println("Motor parado.");
}

//  Contagem de pulsos do encoder
void count_pulses() {
  int Lstate = digitalRead(encoder_C1);

  if (!Encoder_C1Last && Lstate) {
    int val = digitalRead(encoder_C2);
    if (!val && direction_m) direction_m = false;
    else if (val && !direction_m) direction_m = true;
  }

  Encoder_C1Last = Lstate;
  if (!direction_m) pulse_number++;
  else pulse_number--;
}
