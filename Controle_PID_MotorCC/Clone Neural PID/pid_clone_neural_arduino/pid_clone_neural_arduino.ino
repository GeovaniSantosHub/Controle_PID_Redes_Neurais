#include <Arduino.h>
#include "pid_clone_int8.h"

// ---- Biblioteca do TensorFlow Lite Micro ----
#include "TensorFlowLite.h"
#include "tensorflow/lite/micro/all_ops_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"

// INSIRIR VALORES 
float ERRO_SCALE = 502.14;  
float PWM_SCALE  = 255.0;  


// Buffer de tensores para TFLite Micro (16KB é suficiente p/ redes pequenas)
constexpr int kTensorArenaSize = 16 * 1024;
uint8_t tensor_arena[kTensorArenaSize];

// Interpreter TFLite Micro
tflite::MicroInterpreter* interpreter;
TfLiteTensor* input;
TfLiteTensor* output;

// Variáveis do controle
float erro      = 0, erro_ant = 0;
float pwm       = 0, pwm_ant  = 0;

void setup()
{
    Serial.begin(115200);

    // ---- Carrega o modelo .tflite incorporado no .h ----
    const tflite::Model* model = tflite::GetModel(pid_clone_int8);
    if (model->version() != TFLITE_SCHEMA_VERSION)
    {
        Serial.println("ERRO: Modelo TFLite com versão incompatível!");
        while (true);
    }

    // Resolvedor de operações (usa todas do TFLite Micro)
    static tflite::AllOpsResolver resolver;

    // Instancia interpreter
    static tflite::MicroInterpreter static_interpreter(
        model, resolver, tensor_arena, kTensorArenaSize, nullptr);

    interpreter = &static_interpreter;

    if (interpreter->AllocateTensors() != kTfLiteOk)
    {
        Serial.println("Erro ao alocar tensores!");
        while (true);
    }

    input = interpreter->input(0);
    output = interpreter->output(0);

    Serial.println("Modelo Neural carregado com sucesso!");
}

void loop()
{
    // ======================================================
    // 1. LEITURA DO PROCESSO (substitua pelo seu sistema)
    // ======================================================
    float setpoint   = 300.0;        // exemplo
    float velocidade = 250.0;        // exemplo
    // Aqui você usa o encoder real

    // ======================================================
    // 2. CÁLCULO DO ERRO
    // ======================================================
    erro = setpoint - velocidade;

    // ======================================================
    // 3. MONTAR VETOR DE ENTRADA:
    //    [erro(t), erro(t-1), pwm(t-1)]
    // ======================================================
    float x0 = erro     / ERRO_SCALE;
    float x1 = erro_ant / ERRO_SCALE;
    float x2 = pwm_ant  / PWM_SCALE;

    // Certifique-se de que está entre [-1, 1]
    x0 = constrain(x0, -1.0, 1.0);
    x1 = constrain(x1, -1.0, 1.0);
    x2 = constrain(x2, -1.0, 1.0);

    // ======================================================
    // 4. ALIMENTAR A REDE NEURAL
    // ======================================================
    input->data.int8[0] = (int8_t)round(x0 / input->params.scale + input->params.zero_point);
    input->data.int8[1] = (int8_t)round(x1 / input->params.scale + input->params.zero_point);
    input->data.int8[2] = (int8_t)round(x2 / input->params.scale + input->params.zero_point);

    interpreter->Invoke();

    // ======================================================
    // 5. DESNORMALIZAR SAÍDA
    // ======================================================
    int8_t y_q = output->data.int8[0];

    float y_n = (y_q - output->params.zero_point) * output->params.scale;
    pwm = y_n * PWM_SCALE;      // desnormalizado
    pwm = constrain(pwm, 0, 255);

    // ======================================================
    // 6. APLICAR PWM AO MOTOR
    // ======================================================
    analogWrite(5, (int)pwm);

    // ======================================================
    // 7. ATUALIZAR VARIÁVEIS
    // ======================================================
    erro_ant = erro;
    pwm_ant  = pwm;

    // ======================================================
    // DEBUG
    // ======================================================
    Serial.print("erro:");
    Serial.print(erro);
    Serial.print(" pwm:");
    Serial.println(pwm);

    delay(20);
}
