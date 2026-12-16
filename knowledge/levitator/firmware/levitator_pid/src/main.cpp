// SISTEMA DE LEVITAÇÃO - PID DISCRETO (versão Tustin)
//  - Integral discretizada por Tustin/Trapezoidal
//  - Anti-windup por back-calculation (Tt)
//  - Derivada sobre a medida (evita "kick" derivativo)
// ----------------------------------------------------

#include <Arduino.h>

// ----------------------------------------------------
// CONFIGURAÇÃO DOS PINOS - ARDUINO
// ----------------------------------------------------
#define FAN_PWM   9   // IRF3205 Gate (via 4N25)
#define TRIG_PIN  4
#define ECHO_PIN  5

// ----------------------------------------------------
// CONSTANTES DE CALIBRAÇÃO
// ----------------------------------------------------
const float TUBO_CM  = 50.0;   // Comprimento total do tubo (sensor no topo, distância 0 no topo)
const float BOLA_CM  = 7.0;    // Diâmetro da bola
const float ALTURA_MAX = TUBO_CM - BOLA_CM; // altura máxima da base da bola (bola encostada no topo do tubo)
float ref = 20.0;              // Altura alvo inicial (altura da base da bola em relação ao fundo do tubo)

// Ganhos PID (calibrados)
float Kp = 4.4577;
float Ki = 3.4633;
float Kd = 1.4344;

// ----------------------------------------------------
// VARIÁVEIS DO CONTROLADOR (equivalentes ao script MATLAB)
// ----------------------------------------------------
float erro = 0, erro_ant = 0;
float I_term = 0;         // equivalente a I(k) no MATLAB (SEM multiplicar por Ki ainda)
float u_ant = 0;          // u(k-1) sem saturação -> para o anti-windup
float u_sat_ant = 0;      // u_sat(k-1) aplicado   -> para o anti-windup
float altura_ant = 0;     // y(k-1), para a derivada sobre a medida
float D_filt = 0;         // estado do filtro passa-baixa da derivada

unsigned long t_anterior = 0;
unsigned long tempo_inicial = 0;

void setup() {

  Serial.begin(9600);

  tempo_inicial = millis();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(FAN_PWM, OUTPUT);

  Serial.println("Tempo;Referencia;Altura;PWM");
}

void loop() {
  // ----------------------------------------------------
  // 1. TEMPO DE AMOSTRAGEM (Ts)
  // ----------------------------------------------------
  unsigned long t_atual = millis();
  float Ts = (t_atual - t_anterior) / 1000.0;
  if (Ts <= 0) Ts = 0.02; // proteção (mesmo período do delay(20) no final do loop)
  t_anterior = t_atual;

  // ----------------------------------------------------
  // 2. LEITURA DO SENSOR E CÁLCULO DA ALTURA
  // ----------------------------------------------------
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duracao = pulseIn(ECHO_PIN, HIGH, 30000);
  float dist_lida = duracao * 0.034 / 2; // distância do SENSOR até o TOPO da bola

  // O sensor mede a distância até o topo da bola. Para obter a altura da
  // BASE da bola em relação ao fundo do tubo, subtraímos também o diâmetro:
  //   altura_atual = TUBO_CM - dist_lida - BOLA_CM
  // (se preferir a altura do CENTRO da bola, use "- BOLA_CM/2.0" no lugar de "- BOLA_CM")
  static float altura_atual = 0;
  if (dist_lida > 0 && dist_lida < TUBO_CM) {
    altura_atual = TUBO_CM - dist_lida - BOLA_CM;
    altura_atual = constrain(altura_atual, 0.0, ALTURA_MAX); // trava fisicamente no tubo
  }
  // se a leitura falhar (fora da faixa), altura_atual mantém o último valor válido

  // ----------------------------------------------------
  // 3. PROCESSADOR DE COMANDOS SERIAL
  // ----------------------------------------------------
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.toUpperCase();
    if (cmd.startsWith("SET ")) {
      if (cmd.indexOf("REF=") >= 0) ref = cmd.substring(cmd.indexOf("REF=") + 4).toFloat();
      if (cmd.indexOf("KP=") >= 0)  Kp  = cmd.substring(cmd.indexOf("KP=") + 3).toFloat();
      if (cmd.indexOf("KI=") >= 0)  Ki  = cmd.substring(cmd.indexOf("KI=") + 3).toFloat();
      if (cmd.indexOf("KD=") >= 0)  Kd  = cmd.substring(cmd.indexOf("KD=") + 3).toFloat();
      Serial.println(">> PARAMETROS ATUALIZADOS");
    }
  }

  // ----------------------------------------------------
  // 4. CONTROLADOR PID DISCRETO (Tustin + anti-windup)
  // ----------------------------------------------------
  erro = ref - altura_atual;

  // --- Constantes de tempo derivadas dos ganhos (regra prática, igual ao MATLAB) ---
  // Ti = Kp/Ki (tempo integral), Td = Kd/Kp (tempo derivativo)
  float Ti = (Ki > 0.0001) ? (Kp / Ki) : 1e6;   // Ki~0 => Ti muito grande (sem ação integral efetiva)
  float Td = (Kp > 0.0001) ? (Kd / Kp) : 0.0;
  float Tt = (Td > 0.0001) ? sqrt(Ti * Td) : (Ti / 2.0); // tracking time constant

  // --- Termo Integral por Tustin, com anti-windup por back-calculation ---
  // I(k) = I(k-1) + (Ts/2)*(e(k)+e(k-1)) + Tt*(u_sat(k-1) - u(k-1))
  I_term += (Ts / 2.0) * (erro + erro_ant) + Tt * (u_sat_ant - u_ant);

  // --- Termo Derivativo sobre a ALTURA MEDIDA, com filtro passa-baixa ---
  // Sem filtro, ruído do ultrassônico vira picos grandes de derivada (o "dente de serra"
  // que aparece no PWM). O filtro suaviza isso sem reintroduzir kick derivativo,
  // pois continua atuando sobre y, não sobre o erro.
  float D_raw = (altura_atual - altura_ant) / Ts;
  float Tf = (Td > 0.0001) ? (Td / 10.0) : 0.05; // constante de tempo do filtro (regra prática N=10)
  float alpha = Ts / (Tf + Ts);
  D_filt += alpha * (D_raw - D_filt);

  // --- Sinal de controle (PID) ---
  // Observe: -Kd*D_filt, pois D_filt é a derivada (filtrada) de y, não do erro
  float u = Kp * erro + Ki * I_term - Kd * D_filt;

  // --- Saturação do atuador (equivalente ao u_sat do MATLAB) ---
  // Mantido em float até aqui: comparar u_sat_ant-u_ant com valores já truncados
  // para int criava uma correção de anti-windup espúria mesmo sem saturação real.
  float u_sat = constrain(u, 0.0, 255.0);
  int pwm_out = (int)u_sat;

  // --- Atualização das variáveis de estado para a próxima iteração ---
  u_ant = u;
  u_sat_ant = u_sat;
  erro_ant = erro;
  altura_ant = altura_atual;

  // ----------------------------------------------------
  // 5. ATUAÇÃO NO MOSFET
  // ----------------------------------------------------
  analogWrite(FAN_PWM, pwm_out);

  // ----------------------------------------------------
  // 6. TELEMETRIA
  // ----------------------------------------------------
  // Formato CSV com ';' : Tempo;Referencia;Altura;PWM
  // (Saída antiga para o Serial Plotter, desativada:
  //  Alvo_cm, Altura_cm e Esforco_PWM_div10 = pwm_out/10.)
  float tempo = (millis() - tempo_inicial) / 1000.0;

  Serial.print(tempo, 3);
  Serial.print(";");

  Serial.print(ref, 2);
  Serial.print(";");

  Serial.print(altura_atual, 2);
  Serial.print(";");

  Serial.println(pwm_out);



  // ----------------------------------------------------
  // 6. TELEMETRIA PARA O SERIAL PLOTTER
  // ----------------------------------------------------
  //Serial.print("Alvo_cm:");     Serial.print(ref);
  //Serial.print(",");
  //Serial.print("Altura_cm:");   Serial.print(altura_atual);
  //Serial.print(",");
  // PWM dividido por 10 para caber na mesma escala visual do gráfico
  //Serial.print("Esforco_PWM_div10:"); Serial.println(pwm_out / 10.0);
//Serial.print(ref);
//Serial.print(",");
//Serial.println(altura_atual);
//Serial.print(",");
//Serial.println(pwm_out);

  delay(20); // ciclo de ~50Hz
}