#include <Arduino.h>
#include "pid_clone_int8.h"

// ===== TensorFlow Lite Micro =====
#include "tensorflow/lite/micro/all_ops_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"

// =====================================================
// CONSTANTES DE NORMALIZAÇÃO (IGUAIS AO TREINAMENTO)
// =====================================================
const float ERRO_SCALE = 502.14f;
const float PWM_SCALE  = 255.0f;

// =====================================================
// TENSOR ARENA (ESP32 TEM MEMÓRIA SUFICIENTE)
// =====================================================
constexpr int kTensorArenaSize = 25 * 1024;
uint8_t tensor_arena[kTensorArenaSize];

// =====================================================
// TFLITE MICRO OBJECTS
// =====================================================
tflite::MicroInterpreter* interpreter;
TfLiteTensor* input;
TfLiteTensor* output;

// =====================================================
// VARIÁVEIS DE CONTROLE
// =====================================================
float erro      = 0.0f;
float erro_ant  = 0.0f;
float pwm       = 0.0f;
float pwm_ant   = 0.0f;

// =====================================================
void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println("Inicializando Controlador Neural TinyML (ESP32)");

    // -------------------------------------------------
    // Carregar modelo TFLite
    // -------------------------------------------------
    const tflite::Model* model = tflite::GetModel(pid_clone_int8);

    if (model->version() != TFLITE_SCHEMA_VERSION)
    {
        Serial.println("ERRO: Versao do modelo TFLite incompatível!");
        while (true);
    }

    // -------------------------------------------------
    // Resolver de operações
    // -------------------------------------------------
    static tflite::AllOpsResolver resolver;

    // -------------------------------------------------
    // Criar interpreter
    // -------------------------------------------------
    static tflite::MicroInterpreter static_interpreter(
        model,
        resolver,
        tensor_arena,
        kTensorArenaSize
    );

    interpreter = &static_interpreter;

    if (interpreter->AllocateTensors() != kTfLiteOk)
    {
        Serial.println("ERRO: Falha ao alocar tensores!");
        while (true);
    }

    input  = interpreter->input(0);
    output = interpreter->output(0);

    Serial.println("Modelo Neural carregado com sucesso!");
}

// =====================================================
void loop()
{
    // =================================================
    // 1. LEITURA DO PROCESSO (SUBSTITUA PELO SISTEMA REAL)
    // =================================================
    float setpoint   = 300.0f;   // Exemplo
    float velocidade = 250.0f;   // Exemplo (encoder real)

    // =================================================
    // 2. CÁLCULO DO ERRO
    // =================================================
    erro = setpoint - velocidade;

    // =================================================
    // 3. NORMALIZAÇÃO DAS ENTRADAS
    //    [erro(t), erro(t-1), pwm(t-1)]
    // =================================================
    float x0 = erro     / ERRO_SCALE;
    float x1 = erro_ant / ERRO_SCALE;
    float x2 = pwm_ant  / PWM_SCALE;

    // Limitar ao domínio aprendido
    x0 = constrain(x0, -1.0f, 1.0f);
    x1 = constrain(x1, -1.0f, 1.0f);
    x2 = constrain(x2, -1.0f, 1.0f);

    // =================================================
    // 4. QUANTIZAÇÃO DAS ENTRADAS (FLOAT → INT8)
    // =================================================
    int32_t q0 = round(x0 / input->params.scale) + input->params.zero_point;
    int32_t q1 = round(x1 / input->params.scale) + input->params.zero_point;
    int32_t q2 = round(x2 / input->params.scale) + input->params.zero_point;

    // Proteção contra overflow
    q0 = constrain(q0, -128, 127);
    q1 = constrain(q1, -128, 127);
    q2 = constrain(q2, -128, 127);

    input->data.int8[0] = (int8_t)q0;
    input->data.int8[1] = (int8_t)q1;
    input->data.int8[2] = (int8_t)q2;

    // =================================================
    // 5. INFERÊNCIA
    // =================================================
    interpreter->Invoke();

    // =================================================
    // 6. DESQUANTIZAÇÃO DA SAÍDA (INT8 → FLOAT)
    // =================================================
    int8_t y_q = output->data.int8[0];
    float y_n = (y_q - output->params.zero_point) * output->params.scale;

    pwm = y_n * PWM_SCALE;

    // Saturação física do atuador
    pwm = constrain(pwm, 0.0f, 255.0f);

    // =================================================
    // 7. APLICAR PWM (ESP32)
    // =================================================
    // ESP32 usa PWM via LEDC
    const int pwmPin = 5;
    const int pwmChannel = 0;
    const int pwmFreq = 20000;    // 20 kHz
    const int pwmResolution = 8;  // 0–255

    static bool pwmInit = false;
    if (!pwmInit)
    {
        ledcSetup(pwmChannel, pwmFreq, pwmResolution);
        ledcAttachPin(pwmPin, pwmChannel);
        pwmInit = true;
    }

    ledcWrite(pwmChannel, (uint32_t)pwm);

    // =================================================
    // 8. ATUALIZAR ESTADOS
    // =================================================
    erro_ant = erro;
    pwm_ant  = pwm;

    // =================================================
    // DEBUG
    // =================================================
    Serial.print("Erro: ");
    Serial.print(erro);
    Serial.print(" | PWM: ");
    Serial.println(pwm);

    // Período de amostragem (igual ao treino)
    delay(20);
}
