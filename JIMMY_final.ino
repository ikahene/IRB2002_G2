#include <SPI.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>
#include <Adafruit_GFX.h>
#include "glcdfont.c"

// Parámetros que se pueden ajustar sin tocar el resto del código
const bool MOTOR_HABILITADO  = true;
const bool ENCODER_INSTALADO = true;
const bool HX711_INSTALADO   = true;
const bool AS5600_INSTALADO  = true;
const int8_t MOTOR_SENTIDO_RECOGER = -1;
const int8_t ENC_SIGNO_RECOGER = -1;
const bool STOP_CONTACTO_NC = false;
const float HX_CUENTAS_POR_N = 0.0f;
const bool USAR_ACENTOS = true;
const int8_t CABLE_SIGNO = 1;
const int8_t CABLE_CONFIG_DEFECTO = CABLE_SIGNO;
// Modo 04
const bool MODO04_TENSION_ACTIVA = true;
const bool  MODO04_ADMITANCIA = true;
const float KP_ADM      = 200.0f;
const float BANDA_ADM_N = 0.10f;
const float G_FF_ADM    = 0.85f;
const bool USAR_FRENO_DINAMICO = true;

// Cada cuánto se hace cada cosa (ms)
const unsigned long AS_PERIODO_MS  = 20;
const unsigned long VEL_PERIODO_MS = 10;
const unsigned long TFT_DATO_MS    = 40;
const unsigned long LOG_PERIODO_MS = 50;
const unsigned long LOG_PERIODO_ESPEJO_MS = 250;

const float ALFA_FUERZA    = 0.5f;
const float ALFA_ANG       = 0.8f;
const float ALFA_OMEGA     = 0.5f;
const float TAU_OMEGA_FF_S = 0.02f;
const float OMEGA_FF_MAX   = 150.0f;
const float ALFA_VEL_MOTOR = 0.4f;
const float ANG_SALTO_MAX  = 30.0f;
const uint8_t N_ANG_OK_TRAS_SALTO = 10;
const uint8_t AS_FALLAS_MAX = 3;
const unsigned long T_HX_SIN_DATOS_MS = 400;
const float   HX_TASA_MAX_HZ   = 95.0f;
const uint8_t HX_REPETIDAS_MAX = 25;
const uint8_t N_TARA_RAPIDA    = 10;

// Fuerzas en N
const float F_LIMITE_ABS_N    = 25.0f;
const float F_LIMITE_BANCO_N  = 10.0f;
const float F_LIMITE_SESION_N = 7.0f;
const float F_INICIAL_MAX_N   = 0.6f;
const float F_PRE_N           = 0.5f;
const float F_PRE_CAL_N       = 0.6f;
const float F_FLOJO_N         = 0.3f;

// Ángulos en grados, 0 es dedo estirado y positivo es doblar
const float ANG_LIMITE_ABS = 120.0f;
const float ANG_MAX_SEGURO = 150.0f;
const float ANG_MIN_SEGURO = -50.0f;
const float MARGEN_ANG_LIM = 25.0f;
const float ANG_TOL_LIMITE = 5.0f;
const float ANG_INICIO_TOL = 15.0f;
// Opciones que ve el paciente
const uint8_t REPS_OPCIONES[] = {5, 10, 15, 20, 30};
const uint8_t N_REPS_OPC = sizeof(REPS_OPCIONES);
const uint8_t ANG_OPCIONES[] = {45, 55, 65, 75, 90, 105, 120};
const uint8_t N_ANG_OPC = sizeof(ANG_OPCIONES);
const uint8_t REPS_MODO_04 = 5;

// Cuándo una repetición empieza, termina y cuenta
const float UMBRAL_INICIO_DEG  = 8.0f;
const float UMBRAL_RETORNO_DEG = 5.0f;
const float HIST_FASE_DEG      = 5.0f;
const float INTENTO_MIN_DEG    = 10.0f;
const float INTENTO_FRAC_OBJ   = 0.3f;
const float TOL_EXITO_DEG      = 3.0f;
const unsigned long T_CONFIRMA_RETORNO_MS = 150;
const float FRAC_CIERRE        = 0.25f;
const unsigned long T_QUIETO_CIERRE_MS = 700;
const float W_QUIETO_DPS       = 6.0f;
const unsigned long T_QUIETO_MSG_MS = 400;
const float W_REC_ON_DPS   = 8.0f;
const float W_REC_OFF_DPS  = 12.0f;
const unsigned long T_REC_OFF_MS = 80;
const float W_REC_YA_DPS   = 30.0f;
const float CAIDA_REC_DEG  = 2.5f;
const unsigned long T_REC_QUIETO_MS = 120;
const float F_SEG_REC_N    = 0.8f;
const float DEC_REC_CPS2   = 1500.0f;

const float CE_FLEX_MIN_DEG = 20.0f;
const float CE_FLEX_MAX_DEG = 150.0f;
const float CE_RET_TOL_DEG  = 6.0f;
const float CE_QUIETO_DEG   = 2.0f;
const unsigned long CE_T_CONF_MS = 300;
const uint8_t CE_N_CERO = 15;
const float CE_CAMBIO_INVALIDA_DEG = 5.0f;

// Calibración del movimiento (2.3)
const uint8_t CAL_REPS = 3;
const float CAL_UMBRAL_INICIO = 6.0f, CAL_UMBRAL_RET = 4.0f, CAL_INTENTO_MIN = 12.0f;
const float CAL_RET_FRAC = 0.2f;
const float CAL_REPOSO_MAX_DEG = 15.0f;
const unsigned long T_AVISO_CAL_MS = 2500;
const unsigned long CAL_T_MAX_MS     = 120000;
const unsigned long CAL_REP_T_MIN_MS = 400;
const unsigned long CAL_REP_T_MAX_MS = 20000;
const unsigned long T_INICIAL_PROM_MS = 600;
const float ROM_MIN_VALIDO     = 10.0f;
const float CAL_DISPERSION_MAX = 25.0f;
const float K_CABLE_MIN = 0.3f;
const float K_R2_MIN    = 0.7f;
const uint16_t K_N_MIN  = 40;
const uint16_t K_N_PROV = 25;
const float G_FF_CAL    = 0.8f;
const float K_INICIAL_DEF = 12.0f;
const float K_PROV_MAX  = 40.0f;
const float K_R2_PROV   = 0.8f;
const float V_MAX_RECOGER_CAL = 1500.0f;

// Tensión del cable y velocidades del carrete (cuentas/s)
const float KP_F    = 220.0f;
const float KI_F    = 80.0f;
const float I_F_MAX = 400.0f;
const float RAMPA_FREF_NPS = 4.0f;
const float BANDA_F_N = 0.08f;
const float OMEGA_QUIETO_DPS = 5.0f;
const float G_FF = 1.0f;
const float KP_POS = 10.0f;
const float T_ANTICIPO_S = 0.05f;
const bool  FF_DIRECTO = true;
const float V_MAX_RECOGER = 2000.0f;
const float V_MAX_SOLTAR  = 2400.0f;
const float V_MIN_LIMITE  = 1000.0f;
const float FACTOR_VEL_USUARIO = 3.0f;
const float BANDA_PRETENSION_N = 0.2f;
const float V_TOMA_FLOJO = 250.0f;
const float BANDA_SOBRE_N = 0.3f;
const float RANGO_SOBRE_N = 0.5f;
const unsigned long T_PRETENSION_OK_MS = 500;
const unsigned long T_TENSAR_MAX_MS    = 15000;
const float V_TOMA_PRE   = 450.0f;
const float F_CONTACTO_N = 0.15f;
const float KP_PRE       = 200.0f;
const float V_APROX_PRE  = 150.0f;
const float PRE_OK_BAJO_N = 0.25f;
const float PRE_OK_ALTO_N = 0.40f;
const unsigned long T_PRE_OK_MS = 400;

// Fuerza de cada nivel del modo 04
const float F_RES_MIN_N  = 1.5f;
const float F_RES_MAX_N  = 4.5f;
const float F_RES_BASE_N = 2.5f;
const float FACTOR_RES_CAL = 1.5f;
const float NIVELES_RES[] = {0.6f, 0.8f, 1.0f, 1.25f, 1.5f};
const float NIVELES_F_N[] = {1.5f, 2.25f, 3.0f, 3.75f, 4.5f};
const uint8_t N_NIVELES_RES = 5;
const uint8_t NIVEL_RES_INICIAL = 2;
const float V_RECOGER_RESIST = 250.0f;
const float RAMPA_RES_DEG  = 8.0f;
const float P_SUBE_RES = 0.08f;
const float P_BAJA_RES = 0.12f;
const float MIN_RAMPA_RES_DEG = 4.0f;
const bool  RESISTIR_SOLO_SI_OBJETIVO = true;
const float ZONA_FIN_RES_DEG = 12.0f;
const float RANGO_MIN_RES_DEG = 12.0f;
const bool  USAR_MANTENER   = false;
const float T_REF_MANT_S    = 2.0f;
const float T_MANT_MIN_S    = 0.3f;
const float T_MANT_MAX_S    = 3.0f;
const float BANDA_MANT_FRAC = 0.15f;
const float BANDA_MANT_MIN_N = 0.30f;
const float T_MANT_ESPERA_S = 3.0f;
const float ANG_MANT_SALIDA_DEG = 12.0f;
const float RAMPA_MANT_NPS  = 5.0f;

// Seguridad: tensión máxima y motor trabado
const float F_PICO_CRUDO_EXTRA_N = 2.0f;
const float DESV_OPER_N = 1.5f;
const unsigned long T_DESV_OPER_MS = 3000;
const float MARGEN_ALIVIO_N = 1.5f;
const float V_ALIVIO_CPS    = 600.0f;
const float F_EQ_MIN_N      = 0.8f;
const float ACEL_SOLTAR_CPS2 = 12000.0f;
const float V_SOLTAR_CLARO_CPS = 100.0f;

// Para darnos cuenta si el cable quedó enrollado al revés
const bool  REVISAR_SENTIDO      = true;
const long  ENC_SENTIDO_MIN      = 40;
const float F_SENTIDO_TENSO      = 0.3f;
const float F_SENTIDO_MARGEN     = 0.25f;
const float F_SENTIDO_MAX        = 8.0f;
const float ANG_SENTIDO_QUIETO   = 3.0f;
const uint8_t N_VOTOS_SENTIDO    = 3;
const unsigned long T_SENTIDO_ESPERA_MS = 3000;
const long  ENC_SONDEO_SENTIDO   = 400;
const long  ENC_SONDEO_MAX       = 5000;
const float V_SONDEO_SENTIDO     = 300.0f;
const unsigned long T_SONDEO_MAX_MS = 20000;
const unsigned long T_INTERNO_FUERZA_MS = 300;
const unsigned long T_INTERNO_ANG_MS    = 800;
const unsigned long T_PAUSA_BARRA_MS    = 3000;
const unsigned long T_PAUSA_AYUDA_MS    = 20000;
const unsigned long T_CONFIRMA_LIMITE_MS = 3000;
const unsigned long T_OK_REANUDAR_MS = 500;
const float F_LIMITE_OPER_N   = 10.0f;
const float F_ALIVIO_04_N     = 5.5f;
// Topes del guante y límites de emergencia
const float ANG_TOPE_INF      = 0.0f;
const float ANG_TOPE_SUP      = 138.0f;
const float ANG_MIN_CRITICO   = -10.0f;
const float ANG_MAX_CRITICO   = 140.0f;
const long  ENC_TENSAR_MAX    = 1200;
const long  ENC_FLOJO_MAX     = 600;
const unsigned long T_FLOJO_MIN_MS = 2000;
const float F_INICIO_OBJ_N    = 0.45f;
const float F_INICIO_TOL_N    = 0.10f;
const long  ENC_INICIO_MAX    = 200;
const float V_INICIO_SOLTAR   = 120.0f;
const unsigned long T_INICIO_MAX_MS = 3000;
const float ANG_REPOSO_CAL_MAX = 15.0f;
const unsigned long T_REPOSO_VUELTA_MS = 300;
const float CAL_DISP_ABS_DEG  = 20.0f;
const float CAL_DISP_REL      = 0.30f;
const uint8_t CAL_EXTRA_MAX   = 2;
const float V_RECUP_TENSION   = 150.0f;
const long  ENC_RECUP_MAX     = 500;
const unsigned long T_RECUP_INTENTO_MS = 4000;
const long  ENC_RECUP_TOTAL   = 2000;
const float MARGEN_RANGO_DEG  = 20.0f;
const unsigned long T_MOTIVO_MS = 2500;
const long  ENC_ALIVIO_CIEGO  = 150;
const float ANG_CAL_DOBLE_DEG = -5.0f;
const float ANG_TARA_MAX_DEG  = 15.0f;
const float F_LIM_ANG_TIRA_N  = 0.5f;
const float ANG_MARGEN_SENSOR = 8.0f;

// Pantalla Ponte cómodo
const long  COMODO_PASO       = 25;
const float V_COMODO_MIN      = 60.0f;
const float V_COMODO_MAX      = 220.0f;
const unsigned long T_COMODO_RAMPA_MS = 1500;
const float KP_COMODO         = 8.0f;
const float PWM_COMODO_MAX    = 45.0f;
const unsigned long T_COMODO_LISTO_MS = 500;
const long  CUENTAS_VUELTA    = 960;
const float VUELTAS_COMODO    = 0.75f;
const float F_COMODO_MAX_N    = 1.5f;
const unsigned long T_MANT_MOVER_MS = 300;

const float V_INV_HIST_CPS        = 40.0f;
const unsigned long T_INV_CONFIRMA_MS = 40;
const float V_INV_URGENTE_CPS     = 250.0f;
const float F_INV_SOLTAR_N        = 0.35f;
const float W_INV_SOLTAR_DPS      = 10.0f;
const float F_INV_BANDA_04_N      = 0.25f;
const float F_REC_SALIDA_N        = 0.25f;
const float G_FF_SOLTAR           = 1.0f;
const float T_ANT_SOLTAR_S        = 0.05f;
const unsigned long T_INV_REFRACT_MS = 500;
const float F_PAUSA_ALIVIO_N  = 0.3f;
const float V_PAUSA_SOLTAR    = 120.0f;
const long  ENC_PAUSA_MAX     = 300;

const bool ASISTENCIA_EXTREMOS = false;
const float Z_ANCHO_BAJO_DEG = 15.0f;
const float Z_ANCHO_ALTO_DEG = 12.0f;
const float F_ASIST_BAJO_N   = 0.35f;
const float W_INTENCION_DPS  = 3.0f;
const float W_INTENCION_PLENA_DPS = 12.0f;
const float T_ANT_EXTRA_ALTO_S = 0.03f;
const float CAIDA_REC_ALTO_DEG = 1.0f;

// Modo 04 por admitancia, el carrete suelta según lo que mide la celda
const float KC_ADM        = 0.015f;
const uint8_t N_RETRASO_HX = 15;
const float KI_ADM        = 40.0f;
const float G_FF_ADM_MIN  = 0.5f, G_FF_ADM_MAX = 1.2f;
const float ETA_G_ADM     = 1.0f;
const float W_ERR_ADM_DPS = 15.0f;
const float I_ADM_MAX     = 150.0f;
const float RAMPA_ADM_NPS = 25.0f;
const bool  USAR_URES = true;
const float G_URES = 0.8f;
const float V_URES_PLENO_CPS = 150.0f;
// Modo 04 antiguo, lo dejamos de respaldo
const float BANDA_FF_RES_N = 0.3f;
const float SOBRE_RES_N    = 1.0f;
const float FRENO_MAX_PCT  = 100.0f;
const float FRENO_MIN_PCT  = 10.0f;
const bool  ADAPTAR_RES    = false;
const float ADAPT_FACTOR   = 0.85f;
const float ADAPT_FRAC_OBJ = 0.7f;
const float ADAPT_T_FACTOR = 2.5f;
const float PWM_MAX_RESIST = 60.0f;
const float PWM_POR_N_RES  = 2.5f;
const float KA_POR_N_RES   = 3.0f;
const float POR_N_MIN_RES  = 1.0f;
const float POR_N_MAX_RES  = 15.0f;
const float KP_F_RES       = 2.0f;
const float KI_F_RES       = 5.0f;
const float I_F_RES_MAX    = 20.0f;
const float BANDA_F_RES_N  = 0.10f;
const float G_FCEM_RES     = 0.4f;
const float TAU_VMOT_RES_S = 0.06f;
const float RAMPA_SUBE_RES = 60.0f;
const float RAMPA_BAJA_RES = 200.0f;
const float KP_VLIM_RES    = 0.08f;
const float RAMPA_FREF_BAJA_RES = 8.0f;
const float BANDA_SALIDA_RES_N  = 0.3f;
const unsigned long T_SALIDA_RES_MAX_MS = 1500;

// Lazo de velocidad del carrete
// Si todo está quieto apagamos el puente, así el L298N no se calienta
const bool  REPOSO_MOTOR      = true;
const float V_REPOSO_CPS      = 60.0f;
const float F_REPOSO_BANDA_N  = 0.25f;
const unsigned long T_REPOSO_MOTOR_MS = 400;
const bool  USAR_LAZO_VEL = true;
const float PWM_ZM   = 18.0f;
const float KV_PWM   = 0.008f;
const float KP_VEL   = 0.03f;
const float KI_VEL   = 0.08f;
const float I_VEL_MAX = 15.0f;
const float TAU_VREF_S = 0.04f;
const float ACEL_MAX_CPS2 = 3000.0f;
const float V_ARRANQUE_CPS = 20.0f;
const float V_PARADA_CPS   = 8.0f;
const float TAU_W_ADM_S  = 0.06f;
const float W_ZM_ADM_DPS = 6.0f;
const float W_RAPIDO_ADM_DPS = 45.0f;
const float V_ZM_SUAVE_CPS = 60.0f;
const float V_REF_MIN_CPS  = 25.0f;

const int   PWM_MINIMO = 20;
const float PWM_MAX_SESION = 45.0f;
const float PWM_MAX_SOLTAR = 80.0f;
const float PWM_MAX_ABS = 60.0f;
const float RAMPA_PWM_PCT_POR_S = 150.0f;
const unsigned long T_ORDEN_MOTOR_MS = 100;
const unsigned long T_SIN_AVANCE_MS = 700;
const long  ENC_AVANCE_MIN  = 3;
const float V_MIN_MOV_CPS   = 40.0f;
const float V_REF_BLOQ_CPS  = 150.0f;
const unsigned long T_BLOQUEO_MS = 800;
const unsigned long T_ENC_INVERTIDO_MS = 250;
const float V_INVERTIDO_CPS = 120.0f;

const int   PWM_LIBERAR = 25;
const unsigned long T_LIBERAR_MAX_MS = 1200;
const long  ENC_LIBERAR_MAX = 1000;
const unsigned long T_FLOJO_MS = 200;
const float AUMENTO_MAX_LIB_N = 0.5f;
const float V_LIB_FIN_MAX = 140.0f;
const float V_LIB_FIN_MIN = 60.0f;
const float F_LIB_FIN_LENTO_N = 1.0f;
const float F_FIN_FLOJO_N = 0.35f;
const float HOLGURA_FIN_DEG = 4.0f;
const long  ENC_HOLGURA_FIN = 20;
const long  ENC_LIB_FIN_MAX = 350;
const unsigned long T_LIB_FIN_MAX_MS = 8000;
const long ENC_SENTIDO_MAL = 40;
const long ENC_VERIF_FIN   = 150;
const unsigned long T_LIB_TRABADO_MS = 400;
const unsigned long T_VERIF_FIN_MS = 1500;
const unsigned long T_MESETA_FIN_MS = 700;
const float MESETA_FIN_N = 0.05f;
const long  ENC_MESETA_FIN = 30;
const unsigned long T_VERIF_BAJA_MS = 800;
const float BAJA_MIN_N = 0.1f;
const unsigned long T_D4_SUELTO_MS = 500;
const unsigned long T_D4_RECOGER_MS = 1000;
const float F_SIGUE_ON_N  = 1.0f;
const float F_SIGUE_OFF_N = 0.5f;
const float KP_SIGUE      = 300.0f;
const float V_SIGUE_MAX   = 600.0f;
const float V_RECOGER_D4 = 200.0f;
const unsigned long T_RECOGER_D4_MAX_MS = 6000;
const float ANG_RECOGER_MAX = 10.0f;

const int   PWM_PRUEBA = 25;
const unsigned long T_PRUEBA_PULSO_MS = 150;
const unsigned long T_PRUEBA_PAUSA_MS = 200;
const long  ENC_PRUEBA_MIN = 15;
const float F_PRUEBA_MAX_N = 2.0f;

const uint8_t NIVELES_PWM_MANUAL[] = {20, 25, 30, 35, 40, 45, 50};
const uint8_t N_NIVELES_PWM = sizeof(NIVELES_PWM_MANUAL);
const uint8_t NIVEL_PWM_INICIAL = 2;
const unsigned long MANUAL_MAX_CONTINUO_MS = 8000;
const bool RECOGER_MANUAL_SIN_CELDA = false;

const unsigned long ANTIRREBOTE_MS = 30;
const unsigned long LARGA_A0_MS = 1000;
const unsigned long LARGA_A1_MS = 700;
const unsigned long T_GUARDA_VISTA_MS = 250;

const bool PANTALLA_BGR = false;
const int16_t PANTALLA_OFFSET_X = 0;
const int16_t PANTALLA_OFFSET_Y = 0;
const uint32_t PANTALLA_SPI_HZ = 4000000;

// Pines, colores y tipos
const uint8_t PIN_STOP     = 4;
const uint8_t PIN_TFT_CS   = 10;
const uint8_t PIN_TFT_DC   = 9;
const uint8_t PIN_TFT_RST  = 8;
const uint8_t PIN_BOTON_A0 = A0;
const uint8_t PIN_BOTON_A1 = A1;
const uint8_t PIN_MOTOR_ENA  = 5;
const uint8_t PIN_MOTOR_IN1  = 7;
const uint8_t PIN_MOTOR_IN2  = 6;
const uint8_t PIN_MOTOR_ENCA = 3;
const uint8_t PIN_MOTOR_ENCB = 2;
const uint8_t PIN_HX_DOUT = A2;
const uint8_t PIN_HX_SCK  = A3;
const uint8_t AS5600_ADDR = 0x36;

const uint16_t C_FONDO     = 0x1064;
const uint16_t C_PANEL     = 0x18C6;
const uint16_t C_SEL_FONDO = 0x28E6;
const uint16_t C_PIE       = 0x20C6;
const uint16_t C_MAGENTA     = 0xC80F;
const uint16_t C_MAGENTA_OSC = 0x58E9;
const uint16_t C_AMARILLO    = 0xFF09;
const uint16_t C_BLANCO      = 0xFFFF;
const uint16_t C_VERDE       = 0x3EF0;
const uint16_t C_ROJO        = 0xFA6B;
const uint16_t C_NARANJA     = 0xFC60;
const uint16_t C_GRIS        = 0x9C97;
const uint16_t C_GRIS_OSC    = 0x4A2D;

enum EventoBoton : uint8_t { BTN_NADA, BTN_CORTO, BTN_LARGO };
struct Boton {
  uint8_t pin;
  bool raw, estable, largoEmitido;
  unsigned long tCambio, tInicio, largoMs;
};

// Pantallas
enum Vista : uint8_t {
  V_BIENVENIDA, V_MENU, V_COMPONENTES, V_PRUEBA_MOTOR, V_HERRAMIENTAS,
  V_DIAG_AS, V_DIAG_CELDA, V_MANUAL_CFG, V_MANUAL, V_RENDIMIENTO,
  V_CAL_MENU, V_CALENC, V_CALMOV_PREP, V_CALMOV, V_CALMOV_FIN,
  V_SES_PREP, V_SESION, V_SES_FIN, V_STOP, V_MENSAJE, V_REINICIO,
  V_INICIO, V_USUARIO,
  V_COMODO, V_CONFORT
};
enum EstadoAS : uint8_t { AS_NO_DETECTADO, AS_SIN_IMAN, AS_CON_IMAN };
enum EstadoHX : uint8_t { HX_SIN_DATOS, HX_OK, HX_SATURADO, HX_INDETERMINADO };
enum EstadoManual : uint8_t {
  MAN_DETENIDO, MAN_RECOGIENDO, MAN_SOLTANDO, MAN_LIMITE, MAN_SIN_CELDA,
  MAN_SIN_AVANCE, MAN_TIEMPO
};
enum ModoMotor : uint8_t { MM_LIBRE, MM_ACCION, MM_FRENO };
enum FaseRep : uint8_t { FR_REPOSO, FR_FLEXION, FR_EXTENSION };
enum EventoRep : uint8_t { ER_NADA, ER_VALIDA, ER_DESCARTADA };
enum ResLib : uint8_t { LIB_EN_CURSO, LIB_OK, LIB_FALLA };
enum SubSesion : uint8_t { SS_PRETENSION, SS_ACTIVA, SS_FINALIZANDO, SS_ABORTANDO };
enum ClaseFalla : uint8_t { CF_SENSOR_F, CF_SENSOR_A, CF_PAUSA, CF_LIMITE, CF_CRITICA };
enum FaseParada : uint8_t { P_ESPERA_D4, P_LIBERANDO, P_LIBERADO, P_MANUAL, P_RECOGIENDO };
enum EstadoCalEnc : uint8_t { CE_CERO, CE_PROMEDIANDO, CE_FLEXION, CE_RETORNO, CE_LISTO };
enum EstadoCalMov : uint8_t { CM_TENSANDO, CM_INICIAL, CM_CAPTURA, CM_LIBERANDO };
enum EstadoPrueba : uint8_t { PM_LISTO, PM_SOLTAR, PM_PAUSA, PM_RECOGER, PM_FIN };
enum ResPrueba : uint8_t { RP_NO_HECHA, RP_OK, RP_FALLA };

struct CalibCelda { uint32_t magic; long offset; float factor; };

struct CalibAng { uint32_t magic; uint16_t raw0; int8_t signo; uint8_t libre; };

const uint8_t N_BINS = 24;
// Lo que se aprende del paciente en la calibración
struct PerfilMov {
  uint32_t magic;
  uint8_t version, reps, objetivo;
  int8_t cableSigno;
  float angIni, angMaxProm, angMaxMax, angMinProm, angLim;
  float fMinProm, fMaxProm, fMaxMax, fResistProm;
  float velMaxProm, tFlexProm, tExtProm;
  float kCable, kR2;
  float fFlex[N_BINS], fExt[N_BINS];
  uint8_t kValido, consistente, libre1, libre2;
};

struct DetRep {
  uint8_t fase;
  float ang0, umbIni, umbRet, hist, umbIntento;
  float angMax, angMinFase, fMax, fMin, velMax;
  unsigned long tIni, tPico, tRet, tMov;
  float ang0Base;
  float rAngMax, rFMax, rFMin, rVelMax, rTFlex, rTExt;
  bool extInc;
  bool extAvisado;
};

struct LazoVel { bool activo, moviendo, frenar, soloRec; float ref, refF, refR, ff, integ, pwmMax, u, uRes; unsigned long tPedido; };
struct LazoF { float fRef, fRefObj, integ, vPI; unsigned long tPrev; };
struct Liberador {
  bool activo, suave; uint8_t res, etapa;
  long encFlojo, holgura;
  float fMeseta; unsigned long tMeseta; long encMeseta;
  unsigned long t0, tFlojo;
  long enc0; float f0, fMin;
  long encR0, sUlt; float ang0; unsigned long tMov;
  const char *motivo;
};

struct ResistenciaRep { bool on, hecha, mant, sinSubida; float angMax, angMin, angFin, tMant, tMantAcum; unsigned long tMantIni, tMantUs; };
ResistenciaRep rz;
struct PausaSesion { bool on, porAngulo, enCal, reiniciarCal, aliviando; const char *causa; unsigned long t0, tFalla, tOk, tLimite; long encIni; uint8_t n; unsigned long tPrimera; int32_t ultBarra; };
PausaSesion pz;
struct FallaInterna { unsigned long t0, tOk; const char *causa; };
FallaInterna gi;
float angRefOff = 0.0f;
bool angRefHecha = false;
bool sobreTope = false;
long encPre0 = 0, encFlojo0 = 0;
float admIntegMem = 0.0f;
float gAdm = G_FF_ADM;
float admSumE = 0.0f; uint16_t admNE = 0;
float angFlojo0 = 0.0f;
unsigned long tFlojo0 = 0;
bool enFlojo = false;

// Datos de la sesión en curso
struct Sesion {
  uint8_t modo, sub, total, hechas, exitosas, nivel, nFRes;
  float objetivoCfg, objetivo, ang0;
  float fRes, fResIni, sumFRes;
  float sumAngMax, sumFMax, angMaxSes, fMaxSes;
  unsigned long tInicio, tFin, tSub, tPreOk, tUltimo;
  bool resistiendo, objAjustado, libFalla;
  int8_t ultimo;
  float ultimoAng;
  float repSumF; uint16_t repNF;
  float sumFMed; uint8_t nFMed;
  char motivo[28];
  unsigned long msPausa;
  bool fueraRango;
  uint8_t finPag;
  uint8_t motivoRep;
  bool esperaReposo;
  unsigned long tReposo;
  bool repAfectada;
  unsigned long tMotivo;
  bool objOk;
};

struct RepCal { float angMin, angMax, fMin, fMax, velMax, tFlex, tExt; };
struct CalMovDatos {
  uint8_t estado, nValidas, nDescartadas, faseAnt;
  bool abortar;
  unsigned long t0, tSub, tPreOk;
  float angIni, sumIni; uint16_t nIni;
  RepCal reps[CAL_REPS];
  double sx, sy, sxx, sxy, syy; uint16_t nK; long enc0;
  float sumFlex[N_BINS], sumExt[N_BINS];
  uint16_t nFlex[N_BINS], nExt[N_BINS];
  float maxFFlexRep, maxFExtRep, sumMaxFlex, sumMaxExt;
  char msg[28]; uint16_t colorMsg;
  char error[28];
  float kProv;
  unsigned long tMsg, tAviso;
  bool esperaReposo;
  unsigned long tReposo;
  bool repAfectada;
  long encPausa; float angPausa; bool angPausaOk;
  uint8_t extra;
};
struct CalEncDatos {
  uint8_t estado; int8_t signo;
  uint16_t raw0, rawRef;
  float suma, minD, maxD, delta;
  uint8_t n;
  unsigned long t;
  bool cambioPerfil;
  char msg[28]; uint16_t colorMsg;
};
struct PruebaMotor {
  uint8_t estado;
  unsigned long t;
  long enc0, dSoltar, dRecoger;
  float vSoltar, vRecoger;
  bool signoCorregido;
  char msg[28]; uint16_t colorMsg;
};

struct Estadisticas {
  uint32_t nLoop, nAS, nHX, nVel, nCtrlF, nLog;
  float hzLoop, hzAS, hzHX, hzVel, hzCtrlF, hzLog;
  uint32_t loopMaxUs, loopMaxVent, gapD4Vent, gapD4Max, gapD4Sesion;
  unsigned long tVentana;
  uint32_t latCorteUs; long reposoMs;
};

struct BarraCache { int16_t w; uint16_t c; };

void vigilanteStop();

// Pantalla TFT
const uint8_t ICONO_A0 = 1, ICONO_A1 = 2, ICONO_D4 = 3, ICONO_CHECK = 4;
const uint8_t ICONOS[4][5] = {
  { 0x1C, 0x22, 0x22, 0x22, 0x1C },
  { 0x00, 0x00, 0x7F, 0x00, 0x00 },
  { 0x30, 0x3C, 0x3E, 0x3C, 0x30 },
  { 0x08, 0x18, 0x30, 0x0C, 0x03 },
};

uint8_t sigGlifo(const char *&t) {
  if ((t[0] == 'A' && (t[1] == '0' || t[1] == '1')) || (t[0] == 'D' && t[1] == '4')) {
    char d = t[2];
    if (d < '0' || d > '9') {
      uint8_t g = t[0] == 'D' ? ICONO_D4 : (t[1] == '0' ? ICONO_A0 : ICONO_A1);
      t += 2;
      return g;
    }
  }
  uint8_t c = (uint8_t)*t++;
  if (c < 0x80) return c;
  if (c >= 0xC2 && c <= 0xDF) {
    uint8_t d = (uint8_t)*t;
    if ((d & 0xC0) != 0x80) return '?';
    t++;
    uint16_t u = ((uint16_t)(c & 0x1F) << 6) | (d & 0x3F);
    switch (u) {
      case 0xE1: return USAR_ACENTOS ? 0xA0 : 'a';
      case 0xE9: return USAR_ACENTOS ? 0x82 : 'e';
      case 0xED: return USAR_ACENTOS ? 0xA1 : 'i';
      case 0xF3: return USAR_ACENTOS ? 0xA2 : 'o';
      case 0xFA: return USAR_ACENTOS ? 0xA3 : 'u';
      case 0xFC: return USAR_ACENTOS ? 0x81 : 'u';
      case 0xF1: return USAR_ACENTOS ? 0xA4 : 'n';
      case 0xD1: return USAR_ACENTOS ? 0xA5 : 'N';
      case 0xC9: return USAR_ACENTOS ? 0x90 : 'E';
      case 0xC1: return 'A';
      case 0xCD: return 'I';
      case 0xD3: return 'O';
      case 0xDA: return 'U';
      case 0xA1: return USAR_ACENTOS ? 0xAD : '!';
      case 0xBF: return USAR_ACENTOS ? 0xA8 : '?';
      case 0xB0: return USAR_ACENTOS ? 0xF8 : 'o';
      case 0xB7: return USAR_ACENTOS ? 0xFA : '.';
      case 0x3B8: return USAR_ACENTOS ? 0xE9 : 'q';
      default:   return '?';
    }
  }
  if (c >= 0xE0 && c <= 0xEF) {
    uint8_t d1 = (uint8_t)t[0];
    if ((d1 & 0xC0) != 0x80) return '?';
    uint8_t d2 = (uint8_t)t[1];
    if ((d2 & 0xC0) != 0x80) { t++; return '?'; }
    t += 2;
    uint16_t u = ((uint16_t)(c & 0x0F) << 12) | ((uint16_t)(d1 & 0x3F) << 6) | (d2 & 0x3F);
    switch (u) {
      case 0x2713: return ICONO_CHECK;
      case 0x2717: return 'x';
      case 0x2192: return 0x1A;
      case 0x2190: return 0x1B;
      case 0x2191: return 0x18;
      case 0x2193: return 0x19;
      case 0x2022: return 0x07;
      default:     return '?';
    }
  }
  while ((((uint8_t)*t) & 0xC0) == 0x80) t++;
  return '?';
}

uint8_t contarGlifos(const char *t) {
  uint8_t n = 0;
  while (*t) { sigGlifo(t); n++; }
  return n;
}

#define TFT_DELAY 0x80

static const uint8_t INIT_PANTALLA[] = {
  19,
  0x01, TFT_DELAY, 50,
  0x11, TFT_DELAY, 100,
  0x26, 1, 0x04,
  0xB1, 2, 0x0B, 0x14,
  0xC0, 2, 0x08, 0x00,
  0xC1, 1, 0x05,
  0xC5, 2, 0x41, 0x30,
  0xC7, 1, 0xC1,
  0xEC, 1, 0x1B,
  0x3A, 1 | TFT_DELAY, 0x55, 100,
  0x2A, 4, 0x00, 0x00, 0x00, 0x7F,
  0x2B, 4, 0x00, 0x00, 0x00, 0x9F,
  0x36, 1, 0xC8,
  0xB7, 1, 0x00,
  0xF2, 1, 0x00,
  0xE0, 15 | TFT_DELAY,
    0x28, 0x24, 0x22, 0x31, 0x2B, 0x0E, 0x53, 0xA5,
    0x42, 0x16, 0x18, 0x12, 0x1A, 0x14, 0x03, 50,
  0xE1, 15 | TFT_DELAY,
    0x17, 0x1B, 0x1D, 0x0E, 0x14, 0x11, 0x2C, 0xA5,
    0x3D, 0x09, 0x27, 0x2D, 0x25, 0x2B, 0x3C, 50,
  0x13, TFT_DELAY, 10,
  0x29, TFT_DELAY, 255
};

// Guardamos una copia de la pantalla en memoria, para mandarla al PC y para repararla
const bool  ESPEJO_DISPONIBLE = true;
const char VERSION_JIMMY[] = "v12.0b";
const uint8_t ESP_W = 160, ESP_H = 128;
const float ESP_BYTES_POR_MS = 8.0f;
const uint16_t ESP_LINEA_MAX = 120;
uint8_t espFB[ESPEJO_DISPONIBLE ? ESP_W * ESP_H / 2 : 1];
uint16_t espPal[16];
bool espPalNuevo[16];
uint8_t espNPal = 0;
bool espPalExacta = true;
uint8_t espMin[ESP_H], espMax[ESP_H];
bool espejoActivo = false;
unsigned long periodoLog() { return espejoActivo ? LOG_PERIODO_ESPEJO_MS : LOG_PERIODO_MS; }

uint8_t espIndice(uint16_t c) {
  for (uint8_t i = 0; i < espNPal; i++) if (espPal[i] == c) return i;
  if (espNPal < 16) { espPal[espNPal] = c; espPalNuevo[espNPal] = true; return espNPal++; }
  espPalExacta = false;
  uint8_t mejor = 0; long dMin = 0x7FFFFFFF;
  for (uint8_t i = 0; i < 16; i++) {
    long dr = ((c >> 11) & 31) - ((espPal[i] >> 11) & 31), dg = ((c >> 5) & 63) - ((espPal[i] >> 5) & 63), db = (c & 31) - (espPal[i] & 31);
    long d = 4 * dr * dr + dg * dg + 4 * db * db;
    if (d < dMin) { dMin = d; mejor = i; }
  }
  return mejor;
}
inline void espPunto(int16_t x, int16_t y, uint8_t i) {
  uint8_t &b = espFB[y * (ESP_W / 2) + (x >> 1)];
  b = (x & 1) ? (uint8_t)((b & 0x0F) | (i << 4)) : (uint8_t)((b & 0xF0) | i);
}
inline void espMarcar(int16_t y, int16_t x0, int16_t x1) {
  if (x0 < espMin[y]) espMin[y] = x0;
  if (x1 > espMax[y]) espMax[y] = x1;
}
void espRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
  if (!ESPEJO_DISPONIBLE) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > ESP_W) w = ESP_W - x;
  if (y + h > ESP_H) h = ESP_H - y;
  if (w <= 0 || h <= 0) return;
  uint8_t i = espIndice(c);
  for (int16_t yy = y; yy < y + h; yy++) {
    for (int16_t xx = x; xx < x + w; xx++) espPunto(xx, yy, i);
    espMarcar(yy, x, x + w - 1);
  }
}
void espTodoSucio() { for (uint8_t y = 0; y < ESP_H; y++) { espMin[y] = 0; espMax[y] = ESP_W - 1; } }

// Driver propio de la pantalla, va revisando D4 mientras dibuja
class PantallaTFT : public Adafruit_GFX {
public:
  PantallaTFT(uint8_t cs, uint8_t dc, uint8_t rst)
    : Adafruit_GFX(128, 160), _cs(cs), _dc(dc), _rst(rst),
      _spi(PANTALLA_SPI_HZ, MSBFIRST, SPI_MODE0) {}

  void begin() {
    pinMode(_cs, OUTPUT);
    digitalWrite(_cs, HIGH);
    pinMode(_dc, OUTPUT);
    digitalWrite(_dc, HIGH);
    SPI.begin();
    pinMode(_rst, OUTPUT);
    digitalWrite(_rst, HIGH);
    delay(500);
    digitalWrite(_rst, LOW);
    delay(500);
    digitalWrite(_rst, HIGH);
    delay(500);
    ejecutarLista(INIT_PANTALLA);
    setRotation(1);
    setTextWrap(false);
  }

  void textoFondo(int16_t x, int16_t y, const char *t, uint16_t fg,
                  uint16_t bg, uint8_t tam = 1, uint8_t ancho = 0) {
    uint8_t n = 0;
    while (*t || n < ancho) {
      uint8_t c = *t ? sigGlifo(t) : (uint8_t)' ';
      caracter(x, y, c, fg, bg, tam);
      x += 6 * tam;
      n++;
    }
  }

  void textoCentrado(int16_t y, const char *t, uint16_t fg, uint16_t bg,
                     uint8_t tam = 1) {
    int16_t x = (_width - (int16_t)contarGlifos(t) * 6 * tam) / 2;
    textoFondo(x < 0 ? 0 : x, y, t, fg, bg, tam);
  }

  void setRotation(uint8_t r) override {
    rotation = r & 3;
    uint8_t madctl;
    switch (rotation) {
      case 0:  madctl = 0xC0; _width = 128; _height = 160; break;
      case 1:  madctl = 0xA0; _width = 160; _height = 128; break;
      case 2:  madctl = 0x00; _width = 128; _height = 160; break;
      default: madctl = 0x60; _width = 160; _height = 128; break;
    }
    if (PANTALLA_BGR) madctl |= 0x08;
    inicioSPI();
    comando(0x36);
    SPI.transfer(madctl);
    finSPI();
  }

  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (x < 0 || y < 0 || x >= _width || y >= _height) return;
    espRect(x, y, 1, 1, color);
    inicioSPI();
    ventana(x, y, 1, 1);
    SPI.transfer16(color);
    finSPI();
  }

  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h,
                uint16_t color) override {
    if (w < 0) { x += w + 1; w = -w; }
    if (h < 0) { y += h + 1; h = -h; }
    if (x >= _width || y >= _height) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > _width)  w = _width - x;
    if (y + h > _height) h = _height - y;
    if (w <= 0 || h <= 0) return;
    espRect(x, y, w, h, color);
    inicioSPI();
    ventana(x, y, w, h);
    uint32_t n = (uint32_t)w * h;
    while (n--) {
      SPI.transfer16(color);
      if ((n & 0x3F) == 0) vigilanteStop();
    }
    finSPI();
  }

  void restaurarFila(uint8_t y) {
    if (y >= _height || _width != ESP_W) return;
    inicioSPI();
    ventana(0, y, ESP_W, 1);
    const uint8_t *f = &espFB[y * (ESP_W / 2)];
    for (uint8_t x = 0; x < ESP_W / 2; x++) {
      SPI.transfer16(espPal[f[x] & 0x0F]);
      SPI.transfer16(espPal[f[x] >> 4]);
      if ((x & 15) == 15) vigilanteStop();
    }
    finSPI();
  }
  void reafirmar(uint8_t paso) {
    if (paso == 0) { inicioSPI(); comando(0x11); finSPI(); return; }
    ejecutarLista(INIT_PANTALLA, 2, false);
    inicioSPI();
    comando(0x20);
    finSPI();
    setRotation(rotation);
  }

  void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) override {
    fillRect(x, y, w, 1, color);
  }
  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) override {
    fillRect(x, y, 1, h, color);
  }
  void fillScreen(uint16_t color) override {
    fillRect(0, 0, _width, _height, color);
  }

private:
  uint8_t _cs, _dc, _rst;
  SPISettings _spi;

  void inicioSPI() {
    SPI.beginTransaction(_spi);
    digitalWrite(_cs, LOW);
  }
  void finSPI() {
    digitalWrite(_cs, HIGH);
    SPI.endTransaction();
  }
  void comando(uint8_t c) {
    digitalWrite(_dc, LOW);
    SPI.transfer(c);
    digitalWrite(_dc, HIGH);
  }
  void ventana(int16_t x, int16_t y, int16_t w, int16_t h) {
    uint16_t x0 = x + PANTALLA_OFFSET_X, y0 = y + PANTALLA_OFFSET_Y;
    uint16_t x1 = x0 + w - 1,            y1 = y0 + h - 1;
    comando(0x2A);
    SPI.transfer16(x0);
    SPI.transfer16(x1);
    comando(0x2B);
    SPI.transfer16(y0);
    SPI.transfer16(y1);
    comando(0x2C);
  }
  void caracter(int16_t x, int16_t y, uint8_t c, uint16_t fg, uint16_t bg,
                uint8_t s) {
    int16_t w = 6 * s, h = 8 * s;
    if (x < 0 || y < 0 || x + w > _width || y + h > _height) return;
    bool esp = ESPEJO_DISPONIBLE && x + w <= ESP_W && y + h <= ESP_H;
    uint8_t iFg = esp ? espIndice(fg) : 0, iBg = esp ? espIndice(bg) : 0;
    inicioSPI();
    ventana(x, y, w, h);
    for (int16_t fy = 0; fy < h; fy++) {
      uint8_t fila = fy / s;
      for (int16_t fx = 0; fx < w; fx++) {
        uint8_t col = fx / s;
        uint8_t bits = col >= 5 ? 0 : (c >= ICONO_A0 && c <= ICONO_CHECK ? ICONOS[c - 1][col] : font[(uint16_t)c * 5 + col]);
        bool on = (bits >> fila) & 1;
        SPI.transfer16(on ? fg : bg);
        if (esp) espPunto(x + fx, y + fy, on ? iFg : iBg);
      }
      if (esp) espMarcar(y + fy, x, x + w - 1);
      if (s > 1) vigilanteStop();
    }
    finSPI();
    vigilanteStop();
  }
  void ejecutarLista(const uint8_t *p, uint8_t saltar = 0, bool pausas = true) {
    uint8_t cantidad = *p++;
    for (uint8_t i = 0; i < cantidad; i++) {
      uint8_t cmd = *p++;
      uint8_t nArgs = *p++;
      bool conPausa = nArgs & TFT_DELAY;
      nArgs &= ~TFT_DELAY;
      bool enviar = i >= saltar;
      if (enviar) { inicioSPI(); comando(cmd); }
      while (nArgs--) { uint8_t a = *p++; if (enviar) SPI.transfer(a); }
      if (enviar) finSPI();
      if (conPausa) {
        uint16_t ms = *p++;
        if (ms == 255) ms = 500;
        if (enviar && pausas) delay(ms);
      }
    }
  }
};

PantallaTFT screen(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);

const bool REAFIRMAR_AL_CAMBIAR = true;
// Con el calor la pantalla a veces queda blanca, por eso cada rato le repetimos la configuración
const unsigned long T_REAFIRMAR_PERIODO_MS = 2000;
unsigned long tReafPeriodo = 0;
const bool REPINTAR_DESDE_COPIA = true;
const unsigned long T_RESTAURAR_MS = 20;
const uint8_t FILAS_POR_VEZ = 2;
unsigned long tReafirmar = 0, tRestaurar = 0;
bool reafirmarPendiente = false;
uint8_t pasoReafirmar = 0, filaRestaurar = 0;
bool pantallaLista = false;

void pantallaMantenimientoTick() {
  if (!pantallaLista) return;
  unsigned long t = millis();
  if (T_REAFIRMAR_PERIODO_MS && t - tReafPeriodo >= T_REAFIRMAR_PERIODO_MS) { tReafPeriodo = t; reafirmarPendiente = true; }
  if (pasoReafirmar == 0 && reafirmarPendiente) { reafirmarPendiente = false; screen.reafirmar(0); pasoReafirmar = 1; tReafirmar = t; }
  else if (pasoReafirmar == 1 && t - tReafirmar >= 150) { screen.reafirmar(1); pasoReafirmar = 0; }
  if (!REPINTAR_DESDE_COPIA || !ESPEJO_DISPONIBLE || !espPalExacta || t - tRestaurar < T_RESTAURAR_MS) return;
  tRestaurar = t;
  for (uint8_t i = 0; i < FILAS_POR_VEZ; i++) { screen.restaurarFila(filaRestaurar); filaRestaurar = (filaRestaurar + 1) % ESP_H; }
}

Vista vista = V_BIENVENIDA, vistaRetorno = V_MENU;

const unsigned long T_ADMIN_MS = 3000;
bool modoUsuario = false;
bool movUsuarioOk = false;
uint8_t curUsr = 0;
unsigned long tAmbos = 0;
int16_t barraAdmin = -1;
bool comboActivo = false;
volatile bool d4Listo = false;

Vista menuBase() { return modoUsuario ? V_USUARIO : V_MENU; }
Vista menuCal()  { return modoUsuario ? V_CALMOV_PREP : V_CAL_MENU; }
unsigned long vistaDesde = 0;
bool redibujar = true;
uint8_t datoIdx = 0;
unsigned long ultimoDato = 0;

uint8_t curMenu = 0, curCal = 0, curHerr = 0, curManual = 0, curComp = 0;
uint8_t curCmPrep = 0, curPrep = 0, pagCalFin = 0;
uint8_t nivelPwmManual = NIVEL_PWM_INICIAL;

uint8_t idxReps = 1;
uint8_t idxAng  = 0;
uint8_t nivelRes = NIVEL_RES_INICIAL;
uint8_t modoPrep = 3;

bool paradaEnclavada = false;
bool stopPendiente = false;
bool recogiendoConD4 = false;
bool soltandoEnParada = false;
bool reinicioEnSesion = false;
unsigned long tStopDetectUs = 0, tUltD4Us = 0;
char causaParada[28] = "";
bool sesRetenida = false;
unsigned long tParadaIni = 0;
char aviso1[28] = "", aviso2[28] = "";
Estadisticas est;

void motorCorteInmediato();
void motorDetener();
void pararSeguro(const char *causa);
void cambiar(Vista v);
void avisar(const char *a, const char *b, Vista volver);
Vista menuBase();
Vista menuCal();
bool puedeExportar();
void velReset();
bool fuerzaValida();
const char *textoFallaCelda();
void marcarSesion(bool activa);
void sesionImprimirResumen(const char *motivo);
void ajustarObjetivo();
void uiEncabezado(const char *t, uint16_t acento);
void uiPie2(const char *l1, const char *l2);
void uiPie1(const char *t);
namespace CalHX {
  void iniciar();
  void cancelar();
  bool activa();
  void tick();
}

bool botonStopFisico() {
  bool alto = digitalRead(PIN_STOP) == HIGH;
  return STOP_CONTACTO_NC ? alto : !alto;
}

// Se llama muy seguido, si D4 está apretado corta el motor al tiro
void vigilanteStop() {
  unsigned long ahora = micros();
  uint32_t gap = ahora - tUltD4Us;
  tUltD4Us = ahora;
  if (gap > est.gapD4Vent) est.gapD4Vent = gap;
  if (!botonStopFisico() || recogiendoConD4) return;
  motorCorteInmediato();
  if (vista == V_COMODO && !paradaEnclavada) { d4Listo = true; return; }
  if (!stopPendiente && !paradaEnclavada) {
    stopPendiente = true;
    tStopDetectUs = ahora;
  }
}

void estadisticasTick(uint32_t durLoopUs) {
  est.nLoop++;
  if (durLoopUs > est.loopMaxVent) est.loopMaxVent = durLoopUs;
  unsigned long ahora = millis();
  if (ahora - est.tVentana < 1000) return;
  float s = (ahora - est.tVentana) / 1000.0f;
  est.tVentana = ahora;
  est.hzLoop = est.nLoop / s;   est.nLoop = 0;
  est.hzAS = est.nAS / s;       est.nAS = 0;
  est.hzHX = est.nHX / s;       est.nHX = 0;
  est.hzVel = est.nVel / s;     est.nVel = 0;
  est.hzCtrlF = est.nCtrlF / s; est.nCtrlF = 0;
  est.hzLog = est.nLog / s;     est.nLog = 0;
  est.loopMaxUs = est.loopMaxVent; est.loopMaxVent = 0;
  est.gapD4Max = est.gapD4Vent;
  if (vista == V_SESION && est.gapD4Vent > est.gapD4Sesion) est.gapD4Sesion = est.gapD4Vent;
  est.gapD4Vent = 0;
}

// Botones
Boton btnA0 = {PIN_BOTON_A0, HIGH, HIGH, false, 0, 0, LARGA_A0_MS};
Boton btnA1 = {PIN_BOTON_A1, HIGH, HIGH, false, 0, 0, LARGA_A1_MS};
EventoBoton evA0 = BTN_NADA, evA1 = BTN_NADA;
EventoBoton pcEvA0 = BTN_NADA, pcEvA1 = BTN_NADA;
const unsigned long T_PC_SOSTENIDO_MS = 350;
unsigned long pcA0Hasta = 0;
bool ignorarBotones = false;
unsigned long tGuarda = 0;

EventoBoton leerBoton(Boton &b) {
  bool r = digitalRead(b.pin);
  unsigned long ahora = millis();
  if (r != b.raw) { b.raw = r; b.tCambio = ahora; }
  if (ahora - b.tCambio >= ANTIRREBOTE_MS && r != b.estable) {
    b.estable = r;
    if (r == LOW) { b.tInicio = ahora; b.largoEmitido = false; }
    else if (!b.largoEmitido) return BTN_CORTO;
  }
  if (b.estable == LOW && !b.largoEmitido && ahora - b.tInicio >= b.largoMs) {
    b.largoEmitido = true;
    return BTN_LARGO;
  }
  return BTN_NADA;
}

bool presionado(const Boton &b) { return b.estable == LOW; }

bool mantiene(const Boton &b) { return !ignorarBotones && b.estable == LOW; }
bool a0SostenidoPc() { return !ignorarBotones && pcA0Hasta && (long)(pcA0Hasta - millis()) > 0; }

void actualizarBotones() {
  EventoBoton a = leerBoton(btnA0);
  EventoBoton b = leerBoton(btnA1);
  if (ignorarBotones) {
    if (!presionado(btnA0) && !presionado(btnA1) &&
        millis() - tGuarda >= T_GUARDA_VISTA_MS) ignorarBotones = false;
    return;
  }
  if (a != BTN_NADA) evA0 = a;
  if (b != BTN_NADA) evA1 = b;
}

// Motor y encoder
volatile long cuentasMotor = 0;
volatile uint8_t estadoPrevioEncoder = 0;
const int8_t TABLA_QDEC[16] = {
  0, -1, 1, 0,
  1, 0, 0, -1,
  -1, 0, 0, 1,
  0, 1, -1, 0
};

void isrEncoderMotor() {
  uint8_t actual = (digitalRead(PIN_MOTOR_ENCA) << 1) | digitalRead(PIN_MOTOR_ENCB);
  cuentasMotor += TABLA_QDEC[(estadoPrevioEncoder << 2) | actual];
  estadoPrevioEncoder = actual;
}

long leerCuentasMotor() {
  noInterrupts();
  long c = cuentasMotor;
  interrupts();
  return c;
}

int8_t encSigno = ENC_SIGNO_RECOGER;
int8_t sentidoCarrete = 1;
// Cuentas del carrete, positivo es recoger cable
long encRecoger() { return encSigno * sentidoCarrete * leerCuentasMotor(); }

float pwmAct = 0.0f, frenoAct = 0.0f, pwmPedido = 0.0f;
int8_t dirAct = 0;
uint8_t modoPedido = MM_LIBRE;
unsigned long tOrdenMotor = 0, tMotorPrev = 0;
bool liberandoDesdeParada = false;
bool encoderVisto = false;
long encUltimoMov = 0;
unsigned long tUltimoMov = 0;

// PWM al puente, positivo recoge
void motorEscribir(float pct) {
  pct = constrain(pct, -100.0f, 100.0f);
  if (!MOTOR_HABILITADO || fabs(pct) < 0.5f) {
    analogWrite(PIN_MOTOR_ENA, 0);
    digitalWrite(PIN_MOTOR_IN1, LOW);
    digitalWrite(PIN_MOTOR_IN2, LOW);
    pwmAct = 0.0f;
    frenoAct = 0.0f;
    dirAct = 0;
    return;
  }
  int8_t dir = (pct > 0 ? 1 : -1) * MOTOR_SENTIDO_RECOGER * sentidoCarrete;
  if (dir != dirAct) {
    analogWrite(PIN_MOTOR_ENA, 0);
    digitalWrite(PIN_MOTOR_IN1, dir > 0 ? HIGH : LOW);
    digitalWrite(PIN_MOTOR_IN2, dir > 0 ? LOW : HIGH);
    dirAct = dir;
  }
  analogWrite(PIN_MOTOR_ENA, (int)(fabs(pct) * 2.55f + 0.5f));
  pwmAct = pct;
  frenoAct = 0.0f;
}

void motorEscribirFreno(float pct) {
  pct = constrain(pct, 0.0f, 100.0f);
  if (!MOTOR_HABILITADO || !USAR_FRENO_DINAMICO || pct < 0.5f) { motorEscribir(0); return; }
  if (dirAct != 2) {
    analogWrite(PIN_MOTOR_ENA, 0);
    digitalWrite(PIN_MOTOR_IN1, HIGH);
    digitalWrite(PIN_MOTOR_IN2, HIGH);
    dirAct = 2;
  }
  analogWrite(PIN_MOTOR_ENA, (int)(pct * 2.55f + 0.5f));
  pwmAct = 0.0f;
  frenoAct = pct;
}

void motorCorteInmediato() {
  analogWrite(PIN_MOTOR_ENA, 0);
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  pwmAct = 0.0f;
  frenoAct = 0.0f;
  dirAct = 0;
  pwmPedido = 0.0f;
  modoPedido = MM_LIBRE;
}

void motorDetener() {
  pwmPedido = 0.0f;
  modoPedido = MM_LIBRE;
  motorEscribir(0);
}

void motorPedir(float pct) {
  pwmPedido = pct;
  modoPedido = MM_ACCION;
  tOrdenMotor = millis();
}
void frenoPedir(float pct) {
  pwmPedido = pct;
  modoPedido = MM_FRENO;
  tOrdenMotor = millis();
}

bool motorPermitido() {
  if (!MOTOR_HABILITADO || stopPendiente) return false;
  if (paradaEnclavada) return vista == V_STOP && (liberandoDesdeParada || recogiendoConD4 || soltandoEnParada);
  if (botonStopFisico()) return false;
  switch (vista) {
    case V_MANUAL: case V_PRUEBA_MOTOR: case V_CALMOV: case V_SESION: case V_COMODO: case V_CONFORT: return true;
    default: return false;
  }
}

// Aplica lo pedido con rampa y respetando los topes
void motorActualizar() {
  unsigned long ahora = millis();
  float dt = (ahora - tMotorPrev) / 1000.0f;
  tMotorPrev = ahora;
  if (dt > 0.1f) dt = 0.1f;

  if (!motorPermitido() || ahora - tOrdenMotor > T_ORDEN_MOTOR_MS || modoPedido == MM_LIBRE) {
    motorDetener();
    return;
  }
  if (modoPedido == MM_FRENO) { motorEscribirFreno(pwmPedido); return; }

  float obj = constrain(pwmPedido, -PWM_MAX_ABS, PWM_MAX_ABS);
  if (fabs(obj) < 0.5f) { motorEscribir(0); return; }
  if (pwmAct != 0.0f && (obj > 0) != (pwmAct > 0)) { motorEscribir(0); return; }

  float mag = fabs(pwmAct), magObj = fabs(obj);
  if (magObj <= mag) mag = magObj;
  else if (mag < PWM_MINIMO) mag = fminf(magObj, (float)PWM_MINIMO);
  else mag = fminf(magObj, mag + RAMPA_PWM_PCT_POR_S * dt);
  motorEscribir(obj > 0 ? mag : -mag);
}

// Si el motor empuja y el encoder no avanza, está trabado
void vigilarEncoder() {
  long c = leerCuentasMotor();
  if (labs(c - encUltimoMov) >= ENC_AVANCE_MIN) {
    encoderVisto = true;
    encUltimoMov = c;
    tUltimoMov = millis();
  }
  if (fabs(pwmAct) < PWM_MINIMO) tUltimoMov = millis();
}

bool motorSinAvance() {
  return ENCODER_INSTALADO && encoderVisto && fabs(pwmAct) >= PWM_MINIMO &&
         millis() - tUltimoMov > T_SIN_AVANCE_MS;
}

LazoVel lv;
float velMotor = 0.0f;
bool antiInvSesion = false;
int8_t invDir = 0;
float fCtrlUlt = 0.0f;
unsigned long tInvPend = 0, tInvUlt = 0;
long velEncPrev = 0;
unsigned long velTPrevUs = 0;

float pwmMaxSoltar() { return fmaxf(lv.pwmMax, PWM_MAX_SOLTAR); }

void velPedir(float cps, float pwmMax) {
  lv.ref = cps;
  lv.ff = 0.0f;
  lv.frenar = lv.soloRec = false;
  lv.uRes = 0.0f;
  lv.pwmMax = pwmMax;
  lv.tPedido = millis();
  lv.activo = true;
}

void velReset() {
  lv.activo = lv.moviendo = lv.frenar = lv.soloRec = false;
  lv.ref = lv.refF = lv.refR = lv.ff = lv.integ = lv.u = 0.0f;
}

void velPedirFF(float cps, float ff, float pwmMax) {
  velPedir(cps - ff, pwmMax);
  lv.ff = ff;
}

float validarInversion(float r);

bool reposoTick(float r);

// Lazo de velocidad a 100 Hz
void lazoVelocidadTick() {
  unsigned long ahoraUs = micros();
  if (ahoraUs - velTPrevUs < VEL_PERIODO_MS * 1000UL) return;
  float dt = (ahoraUs - velTPrevUs) * 1e-6f;
  velTPrevUs = ahoraUs;
  long c = encRecoger();
  float v = (c - velEncPrev) / dt;
  velEncPrev = c;
  if (dt > 0.2f) velMotor = 0.0f;
  else velMotor += ALFA_VEL_MOTOR * (v - velMotor);
  est.nVel++;

  if (!lv.activo) return;
  if (millis() - lv.tPedido > T_ORDEN_MOTOR_MS) { velReset(); return; }
  if (dt > 0.05f) dt = 0.05f;

  lv.refF += (lv.ref - lv.refF) * dt / (TAU_VREF_S + dt);
  float dmax = ACEL_MAX_CPS2 * dt;
  float dBaja = ACEL_SOLTAR_CPS2 * dt;
  if (lv.frenar && lv.ref < -V_SOLTAR_CLARO_CPS) { lv.refF = fminf(lv.refF, lv.ref * 0.5f); if (lv.integ > 0.0f) lv.integ = 0.0f; }
  float dSube = lv.refR < 0.0f ? dBaja : dmax;
  lv.refR += constrain(lv.refF - lv.refR, -dBaja, dSube);
  float r = lv.refR + lv.ff;
  if (lv.soloRec) r = fmaxf(r, 0.0f);
  r = validarInversion(r);
  float u = 0.0f;
  if (reposoTick(r)) { lv.moviendo = false; lv.integ = 0.0f; lv.u = 0.0f; motorPedir(0.0f); return; }
  if (fabs(r) >= V_ARRANQUE_CPS) lv.moviendo = true;
  else if (fabs(r) < V_PARADA_CPS) lv.moviendo = false;
  if (lv.frenar) lv.moviendo = true;
  if (lv.moviendo) {
    float zm = lv.frenar ? PWM_ZM * fminf(1.0f, fabs(r) / V_ZM_SUAVE_CPS) : PWM_ZM;
    if (lv.frenar && r < 0.0f && velMotor < r) zm *= constrain(1.0f - (r - velMotor) / V_ZM_SUAVE_CPS, 0.0f, 1.0f);
    float ff = (r > 0 ? 1.0f : -1.0f) * (zm + fabs(r) * KV_PWM);
    if (USAR_LAZO_VEL && ENCODER_INSTALADO) {
      float e = r - velMotor;
      if (lv.frenar && lv.uRes > 0.0f) ff += lv.uRes * constrain(-velMotor / V_URES_PLENO_CPS, 0.0f, 1.0f);
      float uTent = ff + KP_VEL * e + lv.integ;
      bool sat = uTent >= lv.pwmMax || uTent <= -pwmMaxSoltar();
      if (!sat || ((uTent > 0) != (e > 0)))
        lv.integ = constrain(lv.integ + KI_VEL * e * dt, -I_VEL_MAX, I_VEL_MAX);
      u = ff + KP_VEL * e + lv.integ;
      if ((u > 0) != (r > 0) && !lv.frenar) u = 0.0f;
      if (lv.soloRec && u < 0.0f) u = 0.0f;
    } else {
      u = ff;
    }
    u = constrain(u, -pwmMaxSoltar(), lv.pwmMax);
  } else {
    lv.integ = 0.0f;
  }
  lv.u = u;
  motorPedir(u);
}

// Sensores
// Celda de carga con HX711
const uint32_t CAL_MAGIC = 0xCE11A711;
const float G_STD = 9.80665f;
const uint8_t VENTANA_HX = 10;

bool celdaCalibrada = false;
float hxCuentasPorN = 0.0f;
int32_t hxRaw = 0, hxTara = 0;
bool hxSat = false, hxNuevoCtrl = false, fFiltInit = false;
uint8_t hxRepetidas = 0;
unsigned long hxUltimoMs = 0, hxUltimoUs = 0;
float hxTasaHz = 0.0f;
float fN = 0.0f, fFilt = 0.0f, fNAnt = 0.0f;

bool taraEnCurso = false;
uint8_t taraN = 0;
int64_t taraSuma = 0;

int32_t hxVentana[VENTANA_HX];
uint8_t hxVentanaN = 0, hxVentanaIdx = 0;

bool hxListo() { return digitalRead(PIN_HX_DOUT) == LOW; }

int32_t hxLeerRaw() {
  uint32_t v = 0;
  for (uint8_t i = 0; i < 24; i++) {
    noInterrupts();
    digitalWrite(PIN_HX_SCK, HIGH);
    delayMicroseconds(1);
    v = (v << 1) | (digitalRead(PIN_HX_DOUT) ? 1UL : 0UL);
    digitalWrite(PIN_HX_SCK, LOW);
    interrupts();
    delayMicroseconds(1);
  }
  noInterrupts();
  digitalWrite(PIN_HX_SCK, HIGH);
  delayMicroseconds(1);
  digitalWrite(PIN_HX_SCK, LOW);
  interrupts();
  if (v & 0x800000UL) v |= 0xFF000000UL;
  return (int32_t)v;
}

void hxVentanaAgregar(int32_t v) {
  hxVentana[hxVentanaIdx] = v;
  hxVentanaIdx = (hxVentanaIdx + 1) % VENTANA_HX;
  if (hxVentanaN < VENTANA_HX) hxVentanaN++;
}

int32_t hxVentanaPicoPico() {
  if (hxVentanaN < 2) return -1;
  int32_t mn = hxVentana[0], mx = hxVentana[0];
  for (uint8_t i = 1; i < hxVentanaN; i++) {
    if (hxVentana[i] < mn) mn = hxVentana[i];
    if (hxVentana[i] > mx) mx = hxVentana[i];
  }
  return mx - mn;
}

void cargarCalibracionCelda() {
  hxCuentasPorN = HX_CUENTAS_POR_N;
  CalibCelda c;
  EEPROM.get(0, c);
  bool ok = (c.magic == CAL_MAGIC && c.factor != 0.0f && !isnan(c.factor));
  if (ok) {
    hxTara = c.offset;
    if (HX_CUENTAS_POR_N == 0.0f) hxCuentasPorN = c.factor * 1000.0f / G_STD;
  }
  celdaCalibrada = isfinite(hxCuentasPorN) && fabs(hxCuentasPorN) > 0.001f;
  fFiltInit = false;
}

void hxPoll() {
  if (!HX711_INSTALADO || !hxListo()) return;
  int32_t r = hxLeerRaw();
  unsigned long us = micros();
  if (hxUltimoUs != 0 && us != hxUltimoUs) {
    float hz = 1e6f / (float)(us - hxUltimoUs);
    hxTasaHz = (hxTasaHz == 0.0f) ? hz : hxTasaHz + 0.1f * (hz - hxTasaHz);
  }
  hxUltimoUs = us;
  hxUltimoMs = millis();
  est.nHX++;
  if (r == hxRaw) { if (hxRepetidas < 255) hxRepetidas++; }
  else hxRepetidas = 0;
  hxRaw = r;
  hxSat = (r >= 0x7FFFFF || r <= -0x800000);
  if (hxSat) return;
  hxVentanaAgregar(r);

  if (taraEnCurso) {
    taraSuma += r;
    if (++taraN >= N_TARA_RAPIDA) {
      hxTara = (int32_t)(taraSuma / taraN);
      taraEnCurso = false;
      fFiltInit = false;
      Serial.print(F("# Tara rapida (solo RAM): ")); Serial.println(hxTara);
    }
    return;
  }
  if (!celdaCalibrada) return;
  fNAnt = fN;
  fN = (hxRaw - hxTara) / hxCuentasPorN;
  if (!fFiltInit) { fFilt = fN; fFiltInit = true; }
  else fFilt += ALFA_FUERZA * (fN - fFilt);
  hxNuevoCtrl = true;
}

void taraIniciar() {
  taraEnCurso = true;
  taraN = 0;
  taraSuma = 0;
}

EstadoHX estadoHX() {
  if (!HX711_INSTALADO || hxUltimoMs == 0 ||
      millis() - hxUltimoMs > T_HX_SIN_DATOS_MS) return HX_SIN_DATOS;
  if (est.hzHX > HX_TASA_MAX_HZ || hxRepetidas >= HX_REPETIDAS_MAX) return HX_INDETERMINADO;
  if (hxSat) return HX_SATURADO;
  return HX_OK;
}

bool fuerzaValida() {
  return celdaCalibrada && estadoHX() == HX_OK && !taraEnCurso && fFiltInit &&
         isfinite(fN) && isfinite(fFilt);
}

const char *textoFallaCelda() {
  if (!celdaCalibrada) return "Celda sin calibrar";
  if (taraEnCurso) return "Tarando celda";
  switch (estadoHX()) {
    case HX_SIN_DATOS:     return "HX711 sin datos";
    case HX_SATURADO:      return "Celda saturada";
    case HX_INDETERMINADO: return "HX711 indeterminado";
    default:               return "Lectura celda inválida";
  }
}

// Sensor de ángulo AS5600
EstadoAS asEstado = AS_NO_DETECTADO;
uint8_t asStatus = 0, asAgc = 0, asFallas = 0;
uint16_t asRaw = 0, asMag = 0;
long asUnw = 0;
bool asPrimera = true;
float asCeroDeg = 0.0f;
unsigned long asUltimaConsulta = 0;
bool asNuevo = false;

CalibAng calAng;
bool angCalValida = false;
float angDeg = NAN, angFilt = NAN, omegaDps = 0.0f, omegaFF = 0.0f;
bool angValido = false, angSaltoEvento = false;
uint8_t angSaltos = 0, angOkSeguidas = 0;
unsigned long angTPrev = 0;

bool asLeerRegistros(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_ADDR, (size_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool leerAS5600() {
  uint8_t a[3], b[3];
  if (!asLeerRegistros(0x0B, a, 3) || !asLeerRegistros(0x1A, b, 3)) {
    if (asFallas < 255) asFallas++;
    if (asFallas >= AS_FALLAS_MAX) { asEstado = AS_NO_DETECTADO; asPrimera = true; angValido = false; }
    return false;
  }
  asFallas = 0;
  asStatus = a[0];
  uint16_t raw = (((uint16_t)a[1] << 8) | a[2]) & 0x0FFF;
  asAgc = b[0];
  asMag = (((uint16_t)b[1] << 8) | b[2]) & 0x0FFF;
  if (!(asStatus & 0x20)) {
    asEstado = AS_SIN_IMAN;
    asPrimera = true;
    asRaw = raw;
    angValido = false;
    return true;
  }
  asEstado = AS_CON_IMAN;
  if (asPrimera) { asUnw = raw; asPrimera = false; }
  else {
    int16_t d = (int16_t)raw - (int16_t)asRaw;
    if (d > 2048) d -= 4096;
    if (d < -2048) d += 4096;
    asUnw += d;
  }
  asRaw = raw;
  return true;
}

float envolver180(float g) {
  while (g > 180.0f) g -= 360.0f;
  while (g <= -180.0f) g += 360.0f;
  return g;
}
float rawADeg(int32_t cuentas) { return cuentas * (360.0f / 4096.0f); }

float anguloCalibrado(uint16_t raw) {
  float d = envolver180(rawADeg((int32_t)raw - (int32_t)calAng.raw0));
  float a = calAng.signo * d;
  if (a <= -120.0f) a += 360.0f;
  return a;
}

// Filtro del ángulo, velocidad y descarte de saltos raros
void procesarAngulo() {
  if (!angCalValida) { angValido = false; asNuevo = true; return; }
  unsigned long t = millis();
  float a = anguloCalibrado(asRaw);
  if (angValido && fabs(a - angFilt) > ANG_SALTO_MAX) {
    if (++angSaltos < 3) return;
    angSaltoEvento = true;
    angValido = false;
    angOkSeguidas = 0;
  }
  angSaltos = 0;
  if (angSaltoEvento && angValido && ++angOkSeguidas >= N_ANG_OK_TRAS_SALTO) angSaltoEvento = false;
  angDeg = a;
  if (!angValido) {
    angFilt = a;
    omegaDps = omegaFF = 0.0f;
    angValido = true;
    angTPrev = t;
    asNuevo = true;
    return;
  }
  float dt = (t - angTPrev) / 1000.0f;
  angTPrev = t;
  if (dt <= 0.0f) dt = AS_PERIODO_MS / 1000.0f;
  float prev = angFilt;
  angFilt += ALFA_ANG * (a - angFilt);
  omegaDps += ALFA_OMEGA * ((angFilt - prev) / dt - omegaDps);
  omegaFF += (constrain(omegaDps, -OMEGA_FF_MAX, OMEGA_FF_MAX) - omegaFF) * dt / (TAU_OMEGA_FF_S + dt);
  asNuevo = true;
}

void asTick() {
  if (!AS5600_INSTALADO) return;
  unsigned long ahora = millis();
  if (ahora - asUltimaConsulta < AS_PERIODO_MS) return;
  if (ahora - asUltimaConsulta < 2 * AS_PERIODO_MS) asUltimaConsulta += AS_PERIODO_MS;
  else asUltimaConsulta = ahora;
  if (leerAS5600() && asEstado == AS_CON_IMAN) {
    est.nAS++;
    procesarAngulo();
  }
}

float asDeg()    { return asUnw * (360.0f / 4096.0f); }
float asRawDeg() { return asRaw * (360.0f / 4096.0f); }
bool anguloOk()  { return asEstado == AS_CON_IMAN && angCalValida && angValido; }

// EEPROM: calibraciones, giro de pantalla, perfil e historial
const int EE_SESION = 20, EE_ROT = 28, EE_ANG = 32, EE_PERFIL = 64;
const int EE_POR_N = 400, EE_ENCENDIDOS = 408, EE_HIST = 512;
const uint32_t MAGIC_POR_N = 0x9A2F0001, MAGIC_ENC = 0xE7C0D001, MAGIC_HIST = 0x4A1A5701;
const uint32_t MAGIC_ANG = 0xA5600A01, MAGIC_PERFIL = 0x9E4F1001, MAGIC_SESION = 0x5E5101AA;

PerfilMov perfil;
bool perfilValido = false;
static_assert(EE_PERFIL + sizeof(PerfilMov) <= EE_POR_N, "el perfil pisa la zona siguiente");

float parPorN = PWM_POR_N_RES;
struct GuardaPorN { uint32_t magic; float v; };
float porNGuardado = 0.0f;
void cargarPorN() {
  GuardaPorN g; EEPROM.get(EE_POR_N, g);
  if (g.magic == MAGIC_POR_N && g.v >= POR_N_MIN_RES && g.v <= POR_N_MAX_RES) parPorN = porNGuardado = g.v;
}
void guardarPorN() {
  if (fabs(parPorN - porNGuardado) < 0.05f * porNGuardado) return;
  GuardaPorN g = {MAGIC_POR_N, parPorN};
  EEPROM.put(EE_POR_N, g);
  porNGuardado = parPorN;
  Serial.print(F("# PWM por newton guardado: ")); Serial.println(parPorN, 2);
}

struct GuardaEnc { uint32_t magic; uint16_t n; };
uint16_t nEncendido = 0;
void contarEncendido() {
  GuardaEnc g; EEPROM.get(EE_ENCENDIDOS, g);
  if (g.magic != MAGIC_ENC) g.n = 0;
  g.magic = MAGIC_ENC;
  g.n++;
  EEPROM.put(EE_ENCENDIDOS, g);
  nEncendido = g.n;
}

uint32_t relojBase = 0; unsigned long relojMs = 0;
uint32_t ahoraUnix() { return relojBase ? relojBase + (millis() - relojMs) / 1000UL : 0; }

// Historial de las últimas 100 sesiones, cuando se llena se pisa la más antigua
const uint8_t HIST_MAX = 100;
struct RegSesion {
  uint32_t fecha;
  uint16_t encendido, durS;
  uint8_t modo, nivel, total, hechas, exitosas, fin;
  uint8_t objetivo, angProm, angMax, libre;
  uint16_t fRefCN, fRealCN, fMaxCN;
};
struct CabHist { uint32_t magic; uint16_t n, sig; };
CabHist hist;
int dirReg(uint16_t i) { return EE_HIST + (int)sizeof(CabHist) + (int)i * (int)sizeof(RegSesion); }
void histCargar() {
  EEPROM.get(EE_HIST, hist);
  if (hist.magic != MAGIC_HIST || hist.n > HIST_MAX || hist.sig >= HIST_MAX) { hist = {MAGIC_HIST, 0, 0}; EEPROM.put(EE_HIST, hist); }
}
void histBorrar() { hist = {MAGIC_HIST, 0, 0}; EEPROM.put(EE_HIST, hist); }

void cargarCalAng() {
  EEPROM.get(EE_ANG, calAng);
  angCalValida = calAng.magic == MAGIC_ANG && calAng.raw0 < 4096 &&
                 (calAng.signo == 1 || calAng.signo == -1);
  angValido = false;
}

void guardarCalAng() {
  calAng.magic = MAGIC_ANG;
  EEPROM.put(EE_ANG, calAng);
  angCalValida = true;
  angValido = false;
}

uint8_t indiceDe(const uint8_t *lista, uint8_t n, uint8_t valor, uint8_t defecto) {
  for (uint8_t i = 0; i < n; i++) if (lista[i] == valor) return i;
  return defecto;
}

void cargarPerfil() {
  EEPROM.get(EE_PERFIL, perfil);
  perfilValido = perfil.magic == MAGIC_PERFIL && perfil.version == 2 &&
                 isfinite(perfil.angLim) && perfil.angLim > 5.0f &&
                 perfil.angLim <= ANG_LIMITE_ABS && isfinite(perfil.angIni);
  if (perfilValido) {
    idxReps = indiceDe(REPS_OPCIONES, N_REPS_OPC, perfil.reps, 1);
    idxAng = indiceDe(ANG_OPCIONES, N_ANG_OPC, perfil.objetivo, 0);
    ajustarObjetivo();
  }
}

void guardarPerfil() {
  perfil.magic = MAGIC_PERFIL;
  perfil.version = 2;
  EEPROM.put(EE_PERFIL, perfil);
  perfilValido = true;
}

void invalidarPerfil() {
  perfil.magic = 0;
  EEPROM.put(EE_PERFIL, perfil);
  perfilValido = false;
}

const uint8_t ROT_NORMAL = 1, ROT_GIRADA = 3, MARCA_ROT = 0xA0;
uint8_t rotPantalla = ROT_NORMAL;

void cargarRotacion() {
  uint8_t v;
  EEPROM.get(EE_ROT, v);
  rotPantalla = (v == (MARCA_ROT | ROT_GIRADA)) ? ROT_GIRADA : ROT_NORMAL;
  screen.setRotation(rotPantalla);
}

void girarPantalla() {
  rotPantalla = (rotPantalla == ROT_NORMAL) ? ROT_GIRADA : ROT_NORMAL;
  screen.setRotation(rotPantalla);
  uint8_t v = MARCA_ROT | rotPantalla;
  EEPROM.put(EE_ROT, v);
  redibujar = true;
  Serial.println(rotPantalla == ROT_GIRADA ? F("# Pantalla girada 180 grados") : F("# Pantalla en orientacion normal"));
}

void marcarSesion(bool activa) {
  uint32_t v = activa ? MAGIC_SESION : 0, cur;
  EEPROM.get(EE_SESION, cur);
  if (cur != v) EEPROM.put(EE_SESION, v);
}

// Control del cable
LazoF lf;

bool reposoMot = false;
unsigned long tReposoMot = 0;
bool reposoTick(float r) {
  bool vistaOk = (vista == V_SESION || vista == V_CALMOV) && !lv.frenar && lf.fRef > 0.0f;
  bool sensores = vistaOk && fuerzaValida() && anguloOk();
  if (!REPOSO_MOTOR || !sensores) { reposoMot = false; tReposoMot = 0; return false; }
  float eF = fabs(fFilt - lf.fRef);
  if (reposoMot) {
    if (fabs(r) > 1.5f * V_REPOSO_CPS || eF > F_REPOSO_BANDA_N + 0.1f || fabs(omegaDps) > 8.0f) { reposoMot = false; tReposoMot = 0; }
    return reposoMot;
  }
  bool quieto = fabs(r) < V_REPOSO_CPS && fabs(velMotor) < 100.0f && eF < F_REPOSO_BANDA_N && fabs(omegaDps) < 5.0f;
  if (!quieto) { tReposoMot = 0; return false; }
  if (!tReposoMot) tReposoMot = millis();
  if (millis() - tReposoMot >= T_REPOSO_MOTOR_MS) reposoMot = true;
  return reposoMot;
}

bool lfBandaReposo = false;
bool parActivo = false;
float parU = 0.0f, parInteg = 0.0f, parVel = 0.0f;
unsigned long parT = 0;

float vAvance(float k);
bool segInit = false;
float segOff = 0.0f;
float vffDedo = 0.0f;
float zonaAntExtra = 0.0f;
float zonaAlta = 0.0f;
bool avanceSueltaSiempre = true;
unsigned long segT = 0;

float vSeguimiento(float k, float gFF) {
  float va = vAvance(k);
  float tira = constrain((fCtrlUlt - lf.fRef) / 0.3f, 0.0f, 1.0f);
  float g = va < 0.0f ? gFF + (fmaxf(gFF, G_FF_SOLTAR) - gFF) * tira : gFF;
  if (k == 0.0f || gFF <= 0.0f || !anguloOk()) { segInit = false; vffDedo = 0.0f; return g * va + lf.vPI; }
  unsigned long t = micros();
  float s = (float)encRecoger();
  if (!segInit) { segOff = s - k * angFilt; segInit = true; segT = t; }
  float dt = fminf((t - segT) * 1e-6f, 0.05f);
  segT = t;
  segOff += lf.vPI * dt;
  float ant = T_ANTICIPO_S + zonaAntExtra + (k * omegaFF < 0.0f ? T_ANT_SOLTAR_S * tira : 0.0f);
  float sDes = k * (angFilt + omegaFF * ant) + segOff;
  vffDedo = g * va;
  return vffDedo + KP_POS * (sDes - s);
}

// La celda llega con retraso, así que estimamos la fuerza actual con el movimiento
unsigned long admTH = 0;
float admHist[16]; uint8_t admHi = 0; float admK = 0.0f;
void prediccionReiniciar(float k) {
  float est = (float)encRecoger() - k * angFilt;
  for (uint8_t i = 0; i < 16; i++) admHist[i] = est;
  admK = k; admTH = millis();
}
float fuerzaPredicha(float k) {
  if (k != admK || millis() - admTH > 100) prediccionReiniciar(k);
  float est = (float)encRecoger() - k * angFilt;
  if (millis() - admTH >= 10) { admTH = millis(); admHist[admHi++ & 15] = est; }
  float viejo = admHist[(uint8_t)(admHi - N_RETRASO_HX) & 15];
  return fFilt + KC_ADM * (est - viejo);
}
unsigned long lfTUs = 0;
void lfContinuo(float vMin, float vMax, float fMed) {
  unsigned long t = micros();
  float dt = constrain((t - lfTUs) * 1e-6f, 0.0f, 0.05f);
  lfTUs = t;
  lf.fRef += constrain(lf.fRefObj - lf.fRef, -RAMPA_FREF_NPS * dt, RAMPA_FREF_NPS * dt);
  float e = lf.fRef - fMed;
  float p = KP_F * e;
  float vTent = p + lf.integ;
  bool satAlta = vTent >= vMax, satBaja = vTent <= vMin;
  if (!(satAlta && e > 0) && !(satBaja && e < 0))
    lf.integ = constrain(lf.integ + KI_F * e * dt, -I_F_MAX, I_F_MAX);
  lf.vPI = constrain(p + lf.integ, vMin, vMax);
  est.nCtrlF++;
}

float fuerzaControl(float k) { return (k != 0.0f && anguloOk()) ? fuerzaPredicha(k) : fFilt; }

void lfReset(float f0, float obj) {
  segInit = false;
  lf.fRef = f0;
  lf.fRefObj = obj;
  lf.integ = 0.0f;
  lf.vPI = 0.0f;
  lf.tPrev = hxUltimoMs;
}

// PI de tensión
void lfMuestra(float vMin, float vMax, float fMed) {
  float dt = (hxUltimoMs - lf.tPrev) / 1000.0f;
  lf.tPrev = hxUltimoMs;
  dt = constrain(dt, 0.0f, 0.3f);
  float dF = RAMPA_FREF_NPS * dt;
  lf.fRef += constrain(lf.fRefObj - lf.fRef, -dF, dF);
  float e = lf.fRef - fMed;
  if (lfBandaReposo && fabs(omegaDps) < OMEGA_QUIETO_DPS) {
    if (fabs(e) <= BANDA_F_N) e = 0.0f;
    else e -= (e > 0 ? BANDA_F_N : -BANDA_F_N);
  }
  float p = KP_F * e;
  float vTent = p + lf.integ;
  bool satAlta = vTent >= vMax, satBaja = vTent <= vMin;
  if (!(satAlta && e > 0) && !(satBaja && e < 0))
    lf.integ = constrain(lf.integ + KI_F * e * dt, -I_F_MAX, I_F_MAX);
  lf.vPI = constrain(p + lf.integ, vMin, vMax);
  est.nCtrlF++;
}

float kCableUso() { return (perfilValido && perfil.kValido) ? perfil.kCable : 0.0f; }

float vAvance(float k) {
  if (k == 0.0f || !anguloOk()) return 0.0f;
  return k * omegaFF;
}

int8_t cableSigno() { return CABLE_SIGNO; }

float limiteVelRecoger() {
  if (perfilValido && perfil.kValido && perfil.velMaxProm > 0.0f)
    return constrain(FACTOR_VEL_USUARIO * fabs(perfil.kCable) * perfil.velMaxProm,
                     V_MIN_LIMITE, V_MAX_RECOGER);
  return 0.6f * V_MAX_RECOGER;
}

// Soltar el cable al parar o terminar
Liberador lib;

void libIniciar() {
  lib.activo = true;
  lib.res = LIB_EN_CURSO;
  lib.t0 = millis();
  lib.tFlojo = 0;
  lib.enc0 = leerCuentasMotor();
  lib.f0 = lib.fMin = fFilt;
  lib.motivo = "";
  lib.suave = false;
  lib.etapa = 0;
  velReset();
}

void libIniciarSuave() {
  libIniciar();
  lib.suave = true;
  lib.encR0 = lib.sUlt = encRecoger();
  lib.ang0 = anguloOk() ? angFilt : 0.0f;
  lib.tMov = millis();
  lib.fMeseta = fFilt;
  lib.tMeseta = millis();
  lib.encMeseta = lib.enc0;
  float k = fabs(kCableUso());
  lib.holgura = k > 0.0f ? lround(k * HOLGURA_FIN_DEG) : ENC_HOLGURA_FIN;
}

uint8_t libFalla(const char *m) {
  lib.activo = false;
  lib.res = LIB_FALLA;
  lib.motivo = m;
  velReset();
  motorDetener();
  Serial.print(F("# Liberacion abortada: ")); Serial.println(m);
  return LIB_FALLA;
}

uint8_t libOk(const char *m) {
  lib.activo = false;
  lib.res = LIB_OK;
  lib.motivo = m;
  velReset();
  motorDetener();
  return LIB_OK;
}

float kProvCal = 0.0f;
float kLiberar() { return (vista == V_CALMOV && kProvCal != 0.0f) ? kProvCal : kCableUso(); }

float vSigueExtension() {
  float k = kLiberar();
  if (k == 0.0f || !anguloOk()) return 0.0f;
  return fminf(0.0f, k * omegaFF);
}

uint8_t libTickSuave() {
  unsigned long ahora = millis();
  long c = leerCuentasMotor();
  long sR = encRecoger();
  float k = kLiberar();
  float soltado = (float)(lib.encR0 - sR);
  float porDedo = (k != 0.0f && anguloOk()) ? fmaxf(0.0f, k * (lib.ang0 - angFilt)) : 0.0f;
  float extra = soltado - porDedo;
  bool tope = ahora - lib.t0 > T_LIB_FIN_MAX_MS || extra > ENC_LIB_FIN_MAX;
  if (labs(sR - lib.sUlt) >= 8) { lib.sUlt = sR; lib.tMov = ahora; }
  else if (ahora - lib.tMov > T_LIB_TRABADO_MS && lib.etapa < 2) { lv.integ = -I_VEL_MAX; lib.tMov = ahora; }

  if (lib.etapa == 0) {
    if (fFilt <= F_FIN_FLOJO_N) { lib.etapa = 1; lib.encFlojo = c; }
    else {
      lib.fMin = fminf(lib.fMin, fFilt);
      if (fFilt > lib.fMin + AUMENTO_MAX_LIB_N && soltado < -ENC_SENTIDO_MAL) return libFalla("Motor gira al revés");
      bool sinBaja = lib.fMin > lib.f0 - BAJA_MIN_N;
      if (sinBaja && extra > ENC_VERIF_FIN) return libFalla("La tensión no disminuye");
      if (tope) return libOk("Tope de recorrido");
      if (fFilt < lib.fMeseta - MESETA_FIN_N) { lib.fMeseta = fFilt; lib.tMeseta = ahora; lib.encMeseta = c; }
      if (!sinBaja && ahora - lib.tMeseta > T_MESETA_FIN_MS && labs(c - lib.encMeseta) >= ENC_MESETA_FIN) { lib.etapa = 1; lib.encFlojo = c; lib.motivo = "Revise la tara"; }
      float s = constrain((fFilt - F_FIN_FLOJO_N) / (F_LIB_FIN_LENTO_N - F_FIN_FLOJO_N), 0.0f, 1.0f);
      float masRapido = KP_SIGUE * fmaxf(0.0f, fFilt - lib.fMin - 0.2f);
      float v = -(V_LIB_FIN_MIN + (V_LIB_FIN_MAX - V_LIB_FIN_MIN) * s + masRapido) + vSigueExtension();
      if (lib.etapa == 0) velPedir(fmaxf(v, -V_SIGUE_MAX), PWM_MAX_SESION);
      return LIB_EN_CURSO;
    }
  }
  if (lib.etapa == 1) {
    if (labs(c - lib.encFlojo) >= lib.holgura || tope) { lib.etapa = 2; lib.tFlojo = ahora; }
    else { velPedir(-V_LIB_FIN_MIN + vSigueExtension(), PWM_MAX_SESION); return LIB_EN_CURSO; }
  }
  velPedir(0.0f, PWM_MAX_SESION);
  if (ahora - lib.tFlojo >= T_FLOJO_MS) return libOk(lib.motivo);
  return LIB_EN_CURSO;
}

uint8_t libTick() {
  if (!lib.activo) return lib.res;
  unsigned long ahora = millis();
  if (!MOTOR_HABILITADO) return libFalla("Motor deshabilitado");
  if (!fuerzaValida())   return libFalla("Celda no válida");
  if (lib.suave) return libTickSuave();
  if (fFilt <= F_FLOJO_N) {
    motorPedir(0);
    if (!lib.tFlojo) lib.tFlojo = ahora;
    else if (ahora - lib.tFlojo >= T_FLOJO_MS) {
      lib.activo = false;
      lib.res = LIB_OK;
      motorDetener();
      return LIB_OK;
    }
    return LIB_EN_CURSO;
  }
  lib.tFlojo = 0;
  lib.fMin = fminf(lib.fMin, fFilt);
  if (fFilt > lib.fMin + AUMENTO_MAX_LIB_N)      return libFalla("Tensión sube al soltar");
  bool tope = ahora - lib.t0 > T_LIBERAR_MAX_MS ||
              labs(leerCuentasMotor() - lib.enc0) > ENC_LIBERAR_MAX;
  if (tope) {
    if (lib.fMin > lib.f0 - BAJA_MIN_N) return libFalla("La tensión no disminuye");
    lib.activo = false;
    lib.res = LIB_OK;
    lib.motivo = "Tope de recorrido";
    motorDetener();
    return LIB_OK;
  }
  if (ahora - lib.t0 > T_VERIF_BAJA_MS && lib.fMin > lib.f0 - BAJA_MIN_N)
    return libFalla("La tensión no disminuye");
  motorPedir(-(float)PWM_LIBERAR);
  return LIB_EN_CURSO;
}

float libProgreso() {
  if (lib.res == LIB_OK) return 1.0f;
  float den = lib.f0 - F_FLOJO_N;
  if (den <= 0.01f) return 1.0f;
  return constrain((lib.f0 - fFilt) / den, 0.0f, 1.0f);
}

// Supervisor de seguridad
unsigned long tBloqueo = 0, tInvertido = 0;

const char *vigilarBloqueo() {
  if (!ENCODER_INSTALADO || !lv.activo) { tBloqueo = tInvertido = 0; return nullptr; }
  unsigned long ahora = millis();
  bool fuerte = fabs(lv.refR) >= V_REF_BLOQ_CPS && fabs(pwmAct) >= PWM_MINIMO;
  bool quieto = fabs(velMotor) < V_MIN_MOV_CPS;
  bool cargaExplica = lv.refR > 0 && fuerzaValida() &&
                      (fFilt >= lf.fRef - 0.1f || fFilt >= F_EQ_MIN_N);
  if (fuerte && quieto && !cargaExplica) {
    if (!tBloqueo) tBloqueo = ahora;
    else if (ahora - tBloqueo > T_BLOQUEO_MS)
      return lv.refR > 0 ? "Motor sin respuesta" : "Bloqueo al soltar";
  } else tBloqueo = 0;
  bool arrastre = lv.frenar && pwmAct > 0 && velMotor < 0 && fuerzaValida() && fFilt >= F_EQ_MIN_N;
  bool invertido = fabs(pwmAct) >= PWM_MINIMO && fabs(velMotor) > V_INVERTIDO_CPS &&
                   ((velMotor > 0) != (pwmAct > 0)) && !arrastre;
  if (invertido) {
    if (!tInvertido) tInvertido = ahora;
    else if (ahora - tInvertido > T_ENC_INVERTIDO_MS) return "Encoder invertido";
  } else tInvertido = 0;
  return nullptr;
}

const char *supervisor(bool conAngulo, float angLim, float fLimite, bool chequeoBloqueo) {
  if (!fuerzaValida()) return textoFallaCelda();
  if (fN > F_LIMITE_ABS_N || fFilt > F_LIMITE_ABS_N) return "Tensión > 25 N";
  if (fFilt > fLimite || (fN > fLimite && fNAnt > fLimite) || fN > fLimite + F_PICO_CRUDO_EXTRA_N)
    return "Tensión sobre el límite";
  if (conAngulo) {
    if (asEstado == AS_NO_DETECTADO) return "AS5600 sin comunicación";
    if (asEstado == AS_SIN_IMAN)     return "AS5600 sin imán";
    if (angSaltoEvento)              return "Salto en el ángulo";
    if (!angValido)                  return "Ángulo no válido";
    if (angFilt > ANG_MAX_SEGURO) return "Ángulo sobre el límite";
    if (angFilt < ANG_MIN_SEGURO)          return "Ángulo bajo el mínimo";
  }
  if (chequeoBloqueo) return vigilarBloqueo();
  return nullptr;
}

// Repeticiones y sesiones
// Detector de repeticiones: reposo, doblar y estirar
void detIniciar(DetRep &d, float ang0, float umbIni, float umbRet, float hist, float umbIntento) {
  memset(&d, 0, sizeof(d));
  d.fase = FR_REPOSO;
  d.ang0 = d.ang0Base = ang0;
  d.tMov = millis();
  d.umbIni = umbIni;
  d.umbRet = umbRet;
  d.hist = hist;
  d.umbIntento = umbIntento;
}

bool detQuieto(const DetRep &d, unsigned long ms) { return millis() - d.tMov >= ms; }

uint8_t detCerrar(DetRep &d, unsigned long tRet) {
  d.rAngMax = d.angMax;
  d.rFMax = d.fMax;
  d.rFMin = d.fMin > 1e5f ? 0.0f : d.fMin;
  d.rVelMax = d.velMax;
  d.rTFlex = (d.tPico - d.tIni) / 1000.0f;
  d.rTExt = (tRet > d.tPico ? tRet - d.tPico : 0) / 1000.0f;
  d.fase = FR_REPOSO;
  d.tRet = 0;
  d.extAvisado = false;
  return d.angMax >= d.ang0 + d.umbIntento ? ER_VALIDA : ER_DESCARTADA;
}

uint8_t detTick(DetRep &d, float ang, float f, bool fOk, float omega) {
  unsigned long t = millis();
  if (fabs(omega) > W_QUIETO_DPS) d.tMov = t;
  if (d.fase == FR_REPOSO) {
    if (d.ang0 > d.ang0Base && ang < d.ang0) d.ang0 = fmaxf(d.ang0Base, ang);
    if (ang > d.ang0 + d.umbIni) {
      d.fase = FR_FLEXION;
      d.tIni = d.tPico = t;
      d.angMax = d.angMinFase = ang;
      d.fMax = fOk ? f : 0.0f;
      d.fMin = fOk ? f : 1e6f;
      d.velMax = fabs(omega);
      d.tRet = 0;
    }
    return ER_NADA;
  }
  if (ang > d.angMax) { d.angMax = ang; d.tPico = t; }
  float bajo = d.ang0 + fmaxf(d.umbRet, FRAC_CIERRE * (d.angMax - d.ang0));
  if (d.fase == FR_FLEXION) {
    if (ang < d.angMax - d.hist) { d.fase = FR_EXTENSION; d.angMinFase = ang; }
  } else {
    if (ang < d.angMinFase) d.angMinFase = ang;
    if (ang > d.angMinFase + d.hist) {
      if (d.angMinFase < bajo) {
        float nuevo0 = d.angMinFase;
        uint8_t r = detCerrar(d, t);
        d.ang0 = fmaxf(d.ang0, nuevo0);
        return r;
      }
      if (d.angMax >= d.ang0 + d.umbIntento && !d.extAvisado) { d.extInc = true; d.extAvisado = true; }
      d.fase = FR_FLEXION;
    }
  }
  if (fOk) {
    if (f > d.fMax) d.fMax = f;
    if (f < d.fMin) d.fMin = f;
  }
  if (fabs(omega) > d.velMax) d.velMax = fabs(omega);

  if (ang < d.ang0 + d.umbRet) {
    if (!d.tRet) d.tRet = t;
    else if (t - d.tRet >= T_CONFIRMA_RETORNO_MS) return detCerrar(d, d.tRet);
  } else {
    d.tRet = 0;
    if (d.fase == FR_EXTENSION && ang < bajo && detQuieto(d, T_QUIETO_CIERRE_MS)) {
      uint8_t r = detCerrar(d, d.tMov);
      d.ang0 = fmaxf(d.ang0, ang - 0.5f * d.umbIni);
      return r;
    }
  }
  return ER_NADA;
}

float detBajo(const DetRep &d) { return d.ang0 + fmaxf(d.umbRet, FRAC_CIERRE * (d.angMax - d.ang0)); }

enum { MR_NINGUNO, MR_OBJETIVO, MR_INCOMPLETO, MR_EXT_INC, MR_RAPIDO, MR_LENTO, MR_FLEXION, MR_LECTURA };
const char *const MR_LARGO[] = { "", "Objetivo no alcanzado", "Movimiento incompleto", "Extensión incompleta",
                                 "Demasiado rápido", "Demasiado lento", "Flexión insuficiente", "Repite: se perdió lectura" };
const char *const MR_L1[] = { "", "Objetivo", "Movimiento", "Extensión", "Demasiado", "Demasiado", "Doble", "Repite" };
const char *const MR_L2[] = { "", "no logrado", "incompleto", "incompleta", "rápido", "lento", "más", "otra vez" };
void repMotivoLog(uint8_t m, const char *ctx, float angMax, float meta, float dur) {
  Serial.print(F("# Rep no valida (")); Serial.print(ctx); Serial.print(F("): "));
  Serial.print(MR_LARGO[m]);
  Serial.print(F(" | ang_max=")); Serial.print(angMax, 1);
  Serial.print(F(" requerido=")); Serial.print(meta, 1);
  Serial.print(F(" dur_s=")); Serial.println(dur, 2);
}

enum { IND_DOBLE, IND_DOBLANDO, IND_DOBLE_MAS, IND_ESTIRE, IND_ESTIRANDO, IND_ESTIRE_MAS };
uint8_t indicacion(const DetRep &d, float obj) {
  bool quieto = detQuieto(d, T_QUIETO_MSG_MS);
  if (d.fase == FR_REPOSO) return IND_DOBLE;
  if (d.fase == FR_FLEXION) {
    if (!quieto) return IND_DOBLANDO;
    return d.angMax < obj - TOL_EXITO_DEG ? IND_DOBLE_MAS : IND_ESTIRE;
  }
  return quieto ? IND_ESTIRE_MAS : IND_ESTIRANDO;
}
const char *const IND_CORTO[] = { "Doble dedo", "Doblando", "Doble más", "Estire dedo", "Estirando", "Estire más" };
const char *const IND_LARGO[] = { "Doble el dedo, lento", "Bien, siga doblando", "Doble un poco más",
                                  "Ahora estire el dedo", "Bien, siga estirando", "Estire del todo" };
uint16_t indColor(uint8_t i) { return i == IND_DOBLE ? C_VERDE : i <= IND_DOBLE_MAS ? C_AMARILLO : C_MAGENTA; }

struct { bool on; float angMax, vPrev, wf, w; unsigned long tNeg, tQuieto, tUs, tW; } rc;
void recogidaTick(float k) {
  if (k == 0.0f || !anguloOk()) { rc.on = false; return; }
  float dir = k > 0 ? 1.0f : -1.0f;
  float w = dir * omegaFF, a = dir * angFilt;
  unsigned long t = millis();
  float dtw = fminf((t - rc.tW) / 1000.0f, 0.1f);
  rc.tW = t;
  rc.wf += (w - rc.wf) * dtw / (0.15f + dtw);
  rc.w = w;
  if (!rc.on) {
    if (rc.wf > W_REC_ON_DPS) { rc.on = true; rc.angMax = a; rc.tNeg = 0; rc.tQuieto = t; rc.vPrev = fmaxf(0.0f, lv.refR + lv.ff); rc.tUs = micros(); }
    return;
  }
  if (a > rc.angMax) rc.angMax = a;
  if (w < -W_REC_OFF_DPS) { if (!rc.tNeg) rc.tNeg = t; } else rc.tNeg = 0;
  if (rc.wf > W_REC_ON_DPS) rc.tQuieto = t;
  if (fuerzaValida() && fCtrlUlt > lf.fRef + F_REC_SALIDA_N && rc.w < W_REC_ON_DPS) { rc.on = false; return; }
  float caida = CAIDA_REC_DEG + (CAIDA_REC_ALTO_DEG - CAIDA_REC_DEG) * zonaAlta;
  if ((rc.tNeg && t - rc.tNeg >= T_REC_OFF_MS) || w < -W_REC_YA_DPS || a < rc.angMax - caida ||
      t - rc.tQuieto >= T_REC_QUIETO_MS) rc.on = false;
}
bool recogidaAplicar(float &v, float &ff, float fRef) {
  unsigned long t = micros();
  float dt = fminf((t - rc.tUs) * 1e-6f, 0.05f);
  rc.tUs = t;
  bool fOk = fuerzaValida();
  float fP = fCtrlUlt;
  bool bloquear = rc.on && !(fOk && fP > fRef + F_SEG_REC_N) &&
                  (rc.w > W_QUIETO_DPS || !(fOk && fP > fRef + BANDA_SOBRE_N));
  if (bloquear) {
    v = fmaxf(v, 0.0f);
    ff = fmaxf(ff, 0.0f);
    if (fOk && fP < fRef) v = fmaxf(v, rc.vPrev - DEC_REC_CPS2 * dt);
    rc.vPrev = v;
    return true;
  }
  rc.vPrev = fmaxf(v, 0.0f);
  return false;
}

Sesion ses;
DetRep det;
unsigned long tLogSes = 0;

uint8_t repsConfiguradas()   { return REPS_OPCIONES[idxReps]; }
float objetivoConfigurado()  { return ANG_OPCIONES[idxAng]; }
float limiteAngular()        { return perfilValido ? perfil.angLim : ANG_LIMITE_ABS; }

float fResCalculada(uint8_t nivel) {
  if (nivel >= N_NIVELES_RES) nivel = N_NIVELES_RES - 1;
  return constrain(NIVELES_F_N[nivel], F_RES_MIN_N, F_RES_MAX_N);
}

float rangoCalibrado() { return perfilValido ? perfil.angMaxMax - perfil.angIni : ANG_LIMITE_ABS; }
bool angPermitido(uint8_t i) { return !perfilValido || ANG_OPCIONES[i] <= rangoCalibrado() + 0.5f; }

void ajustarObjetivo() {
  while (idxAng > 0 && !angPermitido(idxAng)) idxAng--;
}

void siguienteObjetivo() {
  for (uint8_t k = 1; k <= N_ANG_OPC; k++) {
    uint8_t j = (idxAng + k) % N_ANG_OPC;
    if (angPermitido(j)) { idxAng = j; return; }
  }
}

float objetivoEfectivo(bool *ajustado) {
  float obj = objetivoConfigurado();
  float lim = limiteAngular() - TOL_EXITO_DEG - 2.0f;
  if (ajustado) *ajustado = obj > lim;
  return obj > lim ? lim : obj;
}

const char *motivoNoSesion(uint8_t modo) {
  if (!MOTOR_HABILITADO) return "Motor deshabilitado";
  if (botonStopFisico()) return "Suelte D4";
  if (!celdaCalibrada)   return "Calibre la celda (2.1)";
  if (!fuerzaValida())   return textoFallaCelda();
  if (!angCalValida)     return "Calibre el encoder (2.2)";
  if (!anguloOk())       return "AS5600 sin lectura";
  if (!perfilValido)     return "Calibre movimiento (2.3)";
  if (fabs(fFilt) > F_INICIAL_MAX_N)  return "Fuerza alta: tarar";
  if (angFilt > perfil.angIni + ANG_INICIO_TOL) return "Estire el dedo";
  if (angFilt < perfil.angIni - 2.0f * ANG_INICIO_TOL) return "Doble un poco el dedo";
  return nullptr;
}

void rzReset() { rz.on = rz.hecha = rz.mant = rz.sinSubida = false; }

// Parte una sesión del modo 03 o 04
void sesionIniciar(uint8_t modo) {
  memset(&ses, 0, sizeof(ses));
  ses.modo = modo;
  ses.total = modo == 4 ? REPS_MODO_04 : repsConfiguradas();
  ses.nivel = nivelRes;
  ses.ang0 = perfil.angIni;
  ses.objetivoCfg = objetivoConfigurado();
  ses.objetivo = objetivoEfectivo(&ses.objAjustado);
  ses.fRes = ses.fResIni = modo == 4 ? fResCalculada(nivelRes) : 0.0f;
  if (perfil.reps != repsConfiguradas() || perfil.objetivo != (uint8_t)objetivoConfigurado()) {
    perfil.reps = repsConfiguradas();
    perfil.objetivo = (uint8_t)objetivoConfigurado();
    guardarPerfil();
  }
  ses.ultimo = -1;
  ses.motivoRep = MR_NINGUNO; ses.objOk = false;
  ses.esperaReposo = false; ses.repAfectada = false;
  admIntegMem = 0.0f; gAdm = G_FF_ADM; admSumE = 0.0f; admNE = 0;
  ses.angMaxSes = -999.0f;
  ses.sub = SS_PRETENSION;
  parActivo = false;
  lfBandaReposo = (modo == 4);
  ses.tSub = millis();
  angSaltoEvento = false;
  lfReset(fFilt, F_PRE_N);
  velReset();
  est.gapD4Sesion = 0;
  float intento = fmaxf(INTENTO_MIN_DEG, INTENTO_FRAC_OBJ * (ses.objetivo - ses.ang0));
  detIniciar(det, ses.ang0, UMBRAL_INICIO_DEG, UMBRAL_RETORNO_DEG, HIST_FASE_DEG, intento);
  rzReset();
  memset(&pz, 0, sizeof(pz));
  gi.t0 = 0;
  encPre0 = encRecoger();
  enFlojo = false;
  marcarSesion(true);
  cambiar(V_SESION);

  Serial.print(F("# SESION modo=0")); Serial.print(modo);
  Serial.print(F(" reps=")); Serial.print(ses.total);
  Serial.print(F(" objetivo_deg=")); Serial.print(ses.objetivo, 1);
  if (ses.objAjustado) { Serial.print(F(" (configurado ")); Serial.print(ses.objetivoCfg, 0); Serial.print(F(", ajustado al limite)")); }
  Serial.print(F(" lim_deg=")); Serial.print(limiteAngular(), 1);
  if (modo == 4) { Serial.print(F(" F_res_N=")); Serial.print(ses.fRes, 2); Serial.print(F(" nivel=")); Serial.print(nivelRes + 1); }
  Serial.println();
  Serial.println(F("D,t_ms,modo,fase,ang_deg,omega_dps,F_N,Fref_N,vref_cps,vmot_cps,pwm_pct,freno_pct,enc,hechas,exitosas"));
  Serial.println(F("R,modo,n,exito,ang_max_deg,f_max_N,f_min_N,t_flex_s,t_ext_s,vel_max_dps,fres_N,f_real_N,pwm_por_N"));
}

// Control de cada modo
bool faseResistible() {
  int8_t cs = cableSigno();
  if (cs > 0) return det.fase == FR_EXTENSION;
  if (cs < 0) return det.fase == FR_FLEXION;
  return false;
}

float suave(float x) { x = constrain(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }

float tMantNivel() {
  float fTop = fResCalculada(N_NIVELES_RES - 1);
  if (ses.fRes <= 0.0f) return 0.0f;
  float t = T_REF_MANT_S * (fTop / ses.fRes - 1.0f);
  return t < T_MANT_MIN_S ? 0.0f : fminf(t, T_MANT_MAX_S);
}

float fRefResistida() {
  float a = angFilt, s;
  if (cableSigno() > 0) {
    if (rz.mant) return ses.fRes;
    float total = rz.angMax - rz.angFin;
    if (total < 5.0f) return F_PRE_N;
    float sube = fmaxf(P_SUBE_RES * total, MIN_RAMPA_RES_DEG);
    float baja = fmaxf(P_BAJA_RES * total, MIN_RAMPA_RES_DEG);
    rz.angMin = fminf(rz.angMin, a);
    float hecho = rz.angMax - rz.angMin;
    float falta = rz.angMin - rz.angFin;
    s = rz.sinSubida ? suave(falta / baja) : fminf(suave(hecho / sube), suave(falta / baja));
    return F_PRE_N + (ses.fRes - F_PRE_N) * s;
  } else {
    float sIn  = (a - (ses.ang0 + UMBRAL_INICIO_DEG)) / RAMPA_RES_DEG;
    float sOut = (limiteAngular() - a) / RAMPA_RES_DEG;
    s = fminf(sIn, sOut);
  }
  s = constrain(s, 0.0f, 1.0f);
  return F_PRE_N + (ses.fRes - F_PRE_N) * s;
}

// Deja el cable con la tensión justa antes de partir
bool preContacto = false;
unsigned long tPreUlt = 0;
bool controlPretension(float fRef, unsigned long &tOk) {
  if (millis() - tPreUlt > 500) preContacto = false;
  tPreUlt = millis();
  if (!fuerzaValida()) { velPedir(0.0f, PWM_MAX_SESION); tOk = 0; return false; }
  if (fFilt >= F_CONTACTO_N) preContacto = true;
  float v;
  if (fFilt < F_CONTACTO_N) v = preContacto ? V_APROX_PRE : V_TOMA_PRE;
  else {
    float e = fRef - fFilt;
    if (fabs(e) < 0.05f) e = 0.0f;
    v = constrain(KP_PRE * e, -V_APROX_PRE, V_APROX_PRE);
  }
  velPedir(v, PWM_MAX_SESION);
  bool enBanda = fFilt >= fRef - PRE_OK_BAJO_N && fFilt <= fRef + PRE_OK_ALTO_N;
  if (!enBanda) { tOk = 0; return false; }
  if (!tOk) tOk = millis();
  return millis() - tOk >= T_PRE_OK_MS;
}

float validarInversion(float r) {
  if (vista != V_SESION) antiInvSesion = false;
  if (!antiInvSesion) { invDir = 0; tInvPend = 0; return r; }
  if (fabs(r) < V_PARADA_CPS) { tInvPend = 0; return r; }
  int8_t d = r > 0 ? 1 : -1;
  if (invDir == 0 || d == invDir) { invDir = d; tInvPend = 0; return r; }
  unsigned long t = millis();
  bool fOk = fuerzaValida();
  bool estira = d < 0 && (lv.frenar || (fOk && fCtrlUlt > lf.fRef + F_INV_SOLTAR_N) || rc.wf < -W_INV_SOLTAR_DPS);
  bool lejos04 = parActivo && fOk && fabs(fCtrlUlt - lf.fRef) > F_INV_BANDA_04_N;
  bool urgente = fabs(r) >= V_INV_URGENTE_CPS || estira || lejos04;
  float hist = V_INV_HIST_CPS * (lv.frenar ? 0.5f : 1.0f) * (t - tInvUlt < T_INV_REFRACT_MS ? 2.0f : 1.0f);
  if (!urgente) {
    if (fabs(r) < hist) { tInvPend = 0; return 0.0f; }
    if (!tInvPend) tInvPend = t;
    if (t - tInvPend < T_INV_CONFIRMA_MS) return 0.0f;
  }
  invDir = d; tInvPend = 0; tInvUlt = t;
  return r;
}

// Modo 03: el carrete sigue al dedo con el cable firme pero suave
void controlAcompanar(bool nuevaF, float fRefObj, float gFF, float k) {
  fCtrlUlt = fuerzaControl(k);
  recogidaTick(gFF > 0.0f ? k : 0.0f);
  float vMaxRec = limiteVelRecoger();
  if (vista == V_CALMOV) vMaxRec = fminf(vMaxRec, V_MAX_RECOGER_CAL);
  lf.fRefObj = fRefObj;

  float fC = fuerzaControl(k);
  bool predice = k != 0.0f && anguloOk();
  if (predice) lfContinuo(-V_MAX_SOLTAR, vMaxRec, fC);
  else if (nuevaF) lfMuestra(-V_MAX_SOLTAR, vMaxRec, fFilt);
  else lfTUs = micros();
  float v = vSeguimiento(k, gFF);
  float ff = vffDedo;

  float g = 1.0f - constrain((fC - lf.fRef - BANDA_SOBRE_N) / RANGO_SOBRE_N, 0.0f, 1.0f);
  if (g < 1.0f) {
    float vb = g * v + (1.0f - g) * lf.vPI;
    if (ff < 0.0f && avanceSueltaSiempre) {
      v = fminf(v, vb);
    } else {
      v = vb;
      ff *= g;
    }
    if (g <= 0.0f) segInit = false;
  }

  float flojo = fuerzaValida() ? constrain((F_FLOJO_N - fC) / F_FLOJO_N, 0.0f, 1.0f) : 0.0f;
  if (flojo > 0.0f) {
    lf.integ = fminf(lf.integ, 0.0f);
    v = fmaxf(v, ff + V_TOMA_FLOJO * flojo);
    if (segInit) {
      float base = k * (angFilt + omegaFF * T_ANTICIPO_S);
      segOff = fmaxf(segOff, (float)encRecoger() - base);
    }
  }
  if (ff < -100.0f && fuerzaValida()) {
    float fl = constrain((F_FLOJO_N - fFilt) / F_FLOJO_N, 0.0f, 1.0f);
    if (fl > 0.0f) v = v * (1.0f - fl) + ff * (1.0f - 0.2f * fl) * fl;
  }
  v = constrain(v, -V_MAX_SOLTAR, vMaxRec);
  ff = constrain(ff, -V_MAX_SOLTAR, vMaxRec);
  bool soloRec = recogidaAplicar(v, ff, lf.fRef);
  v = fminf(v, vMaxRec);
  if (sobreTope) { v = fminf(v, 0.0f); ff = fminf(ff, 0.0f); soloRec = false; }
  if (soloRec) ff = fminf(ff, v);
  if (FF_DIRECTO) velPedirFF(v, ff, PWM_MAX_SESION);
  else velPedir(v, PWM_MAX_SESION);
  lv.soloRec = soloRec;
}

void parEntrar() {
  velReset();
  parActivo = true;
  parInteg = 0.0f;
  parVel = velMotor;
  parU = constrain(PWM_ZM + parPorN * fFilt, 0.0f, PWM_MAX_RESIST);
  parT = micros();
}

void parSalir() {
  if (!parActivo) return;
  parActivo = false;
  lf.integ = lf.vPI = 0.0f;
  segInit = false;
  if (!MODO04_ADMITANCIA) motorPedir(0);
}

void controlPar(bool nuevaF);

// Modo 04: el carrete suelta lo justo para que el dedo sienta la fuerza del nivel
float admFAnt = 0.0f, admInteg = 0.0f, admW = 0.0f;
unsigned long admT = 0;

void controlAdmit(bool nuevaF) {
  (void)nuevaF;
  unsigned long t = micros();
  float k = kCableUso();
  bool conK = k != 0.0f && anguloOk();
  if (!parActivo) {
    parActivo = true;
    lf.integ = lf.vPI = 0.0f;
    segInit = false;
    admT = t;
    admInteg = admIntegMem;
    admW = omegaFF;
    admFAnt = lf.fRef;
    if (conK) prediccionReiniciar(k);
    if (fuerzaValida()) lf.fRef = fmaxf(F_PRE_N, fFilt);
  }
  float dt = fminf((t - admT) * 1e-6f, 0.05f);
  admT = t;
  float rSube = rz.mant ? RAMPA_MANT_NPS : RAMPA_ADM_NPS;
  lf.fRef += constrain(lf.fRefObj - lf.fRef, -RAMPA_ADM_NPS * dt, rSube * dt);

  float f = conK ? fuerzaPredicha(k) : fFilt;
  fCtrlUlt = f;
  float e = lf.fRef - f;
  if (fabs(e) <= BANDA_ADM_N) e = 0.0f;
  else e -= (e > 0 ? BANDA_ADM_N : -BANDA_ADM_N);
  float da = fminf(dt, 0.05f);
  admW += (omegaFF - admW) * da / (TAU_W_ADM_S + da);
  float wAdm = fabs(admW) <= W_ZM_ADM_DPS ? 0.0f : admW - (admW > 0 ? W_ZM_ADM_DPS : -W_ZM_ADM_DPS);
  if (fabs(omegaFF) > W_RAPIDO_ADM_DPS) wAdm = omegaFF;
  float vff = conK ? constrain(gAdm * k * wAdm, -V_MAX_SOLTAR, V_RECOGER_RESIST) : 0.0f;
  if (fabs(omegaFF) > W_ERR_ADM_DPS && lf.fRef >= lf.fRefObj - 0.2f) { admSumE += lf.fRef - f; admNE++; }
  bool alTope = fabs(lv.u) >= 0.95f * PWM_MAX_RESIST && fabs(velMotor) < V_MIN_MOV_CPS;
  if (!(alTope && e > 0.0f)) admInteg = constrain(admInteg + KI_ADM * e * dt, -I_ADM_MAX, I_ADM_MAX);
  float v = constrain(vff + KP_ADM * e + admInteg, -V_MAX_SOLTAR, V_RECOGER_RESIST);
  if (f > F_LIMITE_SESION_N - MARGEN_ALIVIO_N) {
    v = fminf(v, -V_ALIVIO_CPS);
    admInteg = fminf(admInteg, 0.0f);
  }
  bool soloRec = rc.on && recogidaAplicar(v, vff, lf.fRef);
  if (sobreTope) { v = fminf(v, 0.0f); vff = fminf(vff, 0.0f); soloRec = false; }
  if (FF_DIRECTO) velPedirFF(v, vff, PWM_MAX_RESIST);
  else velPedir(v, PWM_MAX_RESIST);
  lv.frenar = !soloRec;
  lv.soloRec = soloRec;
  lv.uRes = (USAR_URES && !soloRec && ses.resistiendo) ? G_URES * parPorN * lf.fRef : 0.0f;
  admFAnt = lf.fRef;
  admIntegMem = admInteg;
}

void adaptarAdmit(float fMeta) {
  if (admNE >= 20 && fMeta > 0.0f) {
    float eMed = admSumE / admNE;
    float g0 = gAdm;
    gAdm = constrain(gAdm - ETA_G_ADM * eMed / fMeta, G_FF_ADM_MIN, G_FF_ADM_MAX);
    Serial.print(F("# 04: error medio=")); Serial.print(eMed, 2);
    Serial.print(F(" N  avance ")); Serial.print(g0, 2); Serial.print(F(" -> ")); Serial.println(gAdm, 2);
  }
  admSumE = 0.0f; admNE = 0;
}

void controlResistencia(bool nuevaF) {
  if (MODO04_ADMITANCIA) controlAdmit(nuevaF);
  else controlPar(nuevaF);
}

void controlPar(bool nuevaF) {
  if (!parActivo) parEntrar();
  unsigned long t = micros();
  float dt = fminf((t - parT) * 1e-6f, 0.05f);
  parT = t;
  float dtF = 0.0f;
  if (nuevaF) {
    dtF = constrain((hxUltimoMs - lf.tPrev) / 1000.0f, 0.0f, 0.3f);
    lf.tPrev = hxUltimoMs;
    lf.fRef += constrain(lf.fRefObj - lf.fRef, -RAMPA_FREF_BAJA_RES * dtF, RAMPA_FREF_NPS * dtF);
  }
  parVel += (velMotor - parVel) * dt / (TAU_VMOT_RES_S + dt);

  if (fFilt > lf.fRef + SOBRE_RES_N) {
    parU = 0.0f;
    parInteg = fminf(parInteg, 0.0f);
    motorPedir(0);
    return;
  }
  float e = lf.fRef - fFilt;
  if (fabs(e) <= BANDA_F_RES_N) e = 0.0f;
  else e -= (e > 0 ? BANDA_F_RES_N : -BANDA_F_RES_N);

  float vExceso = parVel - V_RECOGER_RESIST;
  if (nuevaF && vExceso <= 0.0f && parU < PWM_MAX_RESIST) {
    parInteg = constrain(parInteg + KI_F_RES * e * dtF, -I_F_RES_MAX, I_F_RES_MAX);
    if (lf.fRef > 1.0f)
      parPorN = constrain(parPorN + KA_POR_N_RES * e * dtF, POR_N_MIN_RES, POR_N_MAX_RES);
  }

  float u = PWM_ZM + parPorN * lf.fRef + KP_F_RES * e + parInteg
          + G_FCEM_RES * KV_PWM * parVel;
  if (vExceso > 0.0f) u -= KP_VLIM_RES * vExceso;
  u = constrain(u, 0.0f, PWM_MAX_RESIST);

  float d = u - parU;
  parU += constrain(d, -RAMPA_BAJA_RES * dt, RAMPA_SUBE_RES * dt);
  motorPedir(parU);
}

void controlOponer(bool nuevaF) {
  float k = kCableUso();
  lf.fRefObj = fRefResistida();
  if (MODO04_TENSION_ACTIVA) { controlResistencia(nuevaF); return; }
  if (fFilt > lf.fRef + SOBRE_RES_N) { velPedir(-V_MAX_SOLTAR, PWM_MAX_RESIST); return; }
  if (nuevaF) lfMuestra(-V_MAX_SOLTAR, 0.0f, fFilt);
  float g = constrain((fFilt - (lf.fRef - BANDA_FF_RES_N)) / BANDA_FF_RES_N, 0.0f, 1.0f);
  float vRel = fminf(0.0f, g * G_FF * vAvance(k)) + fminf(0.0f, lf.vPI);
  if (vRel <= -V_REF_MIN_CPS) {
    velPedir(fmaxf(vRel, -V_MAX_SOLTAR), PWM_MAX_RESIST);
    return;
  }
  velReset();
  float duty = FRENO_MAX_PCT * (1.0f - g);
  if (USAR_FRENO_DINAMICO && duty >= FRENO_MIN_PCT) frenoPedir(duty);
  else motorPedir(0);
}

// Cuenta la repetición o dice por qué no valió
void sesionCerrarRep(uint8_t ev) {
  ses.objOk = false;
  if (ev == ER_DESCARTADA) {
    if (det.rAngMax - det.ang0 >= det.umbIni + 4.0f) {
      ses.motivoRep = MR_INCOMPLETO; ses.tMotivo = millis();
      repMotivoLog(MR_INCOMPLETO, "sesion", det.rAngMax, det.ang0 + det.umbIntento, det.rTFlex + det.rTExt);
    } else { Serial.print(F("# Movimiento pequeno ignorado: ang_max=")); Serial.println(det.rAngMax, 1); }
    return;
  }
  bool ok = det.rAngMax >= ses.objetivo - TOL_EXITO_DEG;
  if (ses.repAfectada && !ok) {
    ses.repAfectada = false;
    ses.motivoRep = MR_LECTURA; ses.tMotivo = millis();
    repMotivoLog(MR_LECTURA, "sesion", det.rAngMax, ses.objetivo - TOL_EXITO_DEG, det.rTFlex + det.rTExt);
    return;
  }
  ses.repAfectada = false;
  ses.hechas++;
  if (ok) { ses.exitosas++; ses.motivoRep = MR_NINGUNO; }
  else {
    ses.motivoRep = MR_OBJETIVO; ses.tMotivo = millis();
    repMotivoLog(MR_OBJETIVO, "sesion", det.rAngMax, ses.objetivo - TOL_EXITO_DEG, det.rTFlex + det.rTExt);
  }
  ses.sumAngMax += det.rAngMax;
  ses.sumFMax += det.rFMax;
  ses.ultimo = ok ? 1 : 0;
  ses.ultimoAng = det.rAngMax;
  ses.tUltimo = millis();
  float fMedRep = ses.repNF ? ses.repSumF / ses.repNF : 0.0f;
  ses.repSumF = 0.0f; ses.repNF = 0;
  if (ses.modo == 4) {
    adaptarAdmit(ses.fRes);
    ses.sumFRes += ses.fRes;
    ses.nFRes++;
    if (fMedRep > 0.0f) { ses.sumFMed += fMedRep; ses.nFMed++; }
    bool cuesta = cableSigno() < 0
      ? (det.rAngMax - ses.ang0 < ADAPT_FRAC_OBJ * (ses.objetivo - ses.ang0))
      : (perfil.tExtProm > 0.0f && det.rTExt > ADAPT_T_FACTOR * perfil.tExtProm);
    if (ADAPTAR_RES && cuesta && ses.fRes > F_RES_MIN_N) {
      ses.fRes = fmaxf(F_RES_MIN_N, ses.fRes * ADAPT_FACTOR);
      Serial.print(F("# Resistencia reducida a F_res_N=")); Serial.println(ses.fRes, 2);
    }
  }
  Serial.print(F("R,")); Serial.print(ses.modo); Serial.print(',');
  Serial.print(ses.hechas); Serial.print(',');
  Serial.print(ok ? 1 : 0); Serial.print(',');
  Serial.print(det.rAngMax, 1); Serial.print(',');
  Serial.print(det.rFMax, 2); Serial.print(',');
  Serial.print(det.rFMin, 2); Serial.print(',');
  Serial.print(det.rTFlex, 2); Serial.print(',');
  Serial.print(det.rTExt, 2); Serial.print(',');
  Serial.print(det.rVelMax, 0); Serial.print(',');
  Serial.print(ses.modo == 4 ? ses.fRes : 0.0f, 2); Serial.print(',');
  Serial.print(fMedRep, 2); Serial.print(',');
  Serial.println(ses.modo == 4 ? parPorN : 0.0f, 2);
}

float angAvisoRango() { return perfilValido ? fminf(perfil.angMaxMax + MARGEN_RANGO_DEG, ANG_TOPE_SUP) : ANG_TOPE_SUP; }
float escalaBarraSes() {
  float e = fmaxf(limiteAngular(), ses.objetivo + 10.0f);
  if (perfilValido) e = fmaxf(e, angAvisoRango() + 8.0f);
  return fminf(e, ANG_MAX_CRITICO);
}

int32_t xRetAnt = -1;
void marcasBarraSes() {
  float esc = escalaBarraSes();
  int16_t x0 = 6 + (int16_t)(148.0f * constrain((ses.objetivo - TOL_EXITO_DEG) / esc, 0.0f, 1.0f));
  int16_t x1 = 6 + (int16_t)(148.0f * constrain(ses.objetivo / esc, 0.0f, 1.0f));
  screen.fillRect(x0 - 1, 47, x1 - x0 + 2, 4, C_AMARILLO);
  screen.fillRect(x0 - 1, 61, x1 - x0 + 2, 4, C_AMARILLO);
  if (perfilValido) {
    int16_t xl = 6 + (int16_t)(148.0f * constrain(angAvisoRango() / esc, 0.0f, 1.0f));
    screen.fillRect(xl, 46, 2, 5, C_ROJO);
    screen.fillRect(xl, 61, 2, 5, C_ROJO);
  }
}

float sesDuracionS() {
  if (!ses.tInicio) return 0.0f;
  unsigned long fin = ses.tFin ? ses.tFin : millis();
  unsigned long d = fin - ses.tInicio;
  return (d > ses.msPausa ? d - ses.msPausa : 0) / 1000.0f;
}
float sesPromAngMax() { return ses.hechas ? ses.sumAngMax / ses.hechas : NAN; }
float sesPromFMax()   { return ses.hechas ? ses.sumFMax / ses.hechas : NAN; }
float sesPctExito()   { return ses.hechas ? 100.0f * ses.exitosas / ses.hechas : 0.0f; }
float sesFResProm()   { return ses.nFRes ? ses.sumFRes / ses.nFRes : ses.fResIni; }

uint8_t aByte(float v) { return (uint8_t)constrain(lroundf(v), 0L, 255L); }
uint16_t aCN(float f)  { return (uint16_t)constrain(lroundf(f * 100.0f), 0L, 65535L); }

// Guarda la sesión en el historial
void histGuardar(const char *motivo) {
  if (!ses.tInicio) return;
  RegSesion r;
  memset(&r, 0, sizeof(r));
  r.fecha = relojBase ? ahoraUnix() : millis() / 1000UL;
  r.encendido = nEncendido;
  r.durS = (uint16_t)constrain(lroundf(sesDuracionS()), 0L, 65535L);
  r.modo = ses.modo;
  r.nivel = ses.modo == 4 ? nivelRes + 1 : 0;
  r.total = ses.total; r.hechas = ses.hechas; r.exitosas = ses.exitosas;
  if (!strcmp(motivo, "OK")) r.fin = 0;
  else if (!strcmp(motivo, "PARADA")) r.fin = 2;
  else r.fin = ses.motivo[0] ? 3 : 1;
  r.objetivo = aByte(ses.objetivo);
  r.angProm = ses.hechas ? aByte(sesPromAngMax()) : 0;
  r.angMax = aByte(ses.angMaxSes);
  r.fRefCN = aCN(ses.modo == 4 ? sesFResProm() : F_PRE_N);
  r.fRealCN = aCN(ses.nFMed ? ses.sumFMed / ses.nFMed : 0.0f);
  r.fMaxCN = aCN(ses.fMaxSes);
  EEPROM.put(dirReg(hist.sig), r);
  hist.sig = (hist.sig + 1) % HIST_MAX;
  if (hist.n < HIST_MAX) hist.n++;
  EEPROM.put(EE_HIST, hist);
  if (ses.modo == 4) guardarPorN();
}

// Manda el historial al panel
void histExportar() {
  Serial.println(F("#JIMMY_EXPORT,1"));
  Serial.print(F("I,")); Serial.print(nEncendido); Serial.print(',');
  Serial.print(relojBase ? 1 : 0); Serial.print(',');
  Serial.print(millis() / 1000UL); Serial.print(',');
  Serial.print(hist.n); Serial.print(',');
  Serial.print(perfilValido ? perfil.angMaxProm - perfil.angIni : 0.0f, 1); Serial.print(',');
  Serial.print(perfilValido ? perfil.angLim : 0.0f, 1); Serial.print(',');
  Serial.print(perfilValido ? perfil.kCable : 0.0f, 2); Serial.print(',');
  Serial.println(perfilValido ? perfil.kR2 : 0.0f, 2);
  uint16_t ini = (hist.sig + HIST_MAX - hist.n) % HIST_MAX;
  for (uint16_t k = 0; k < hist.n; k++) {
    RegSesion r;
    EEPROM.get(dirReg((ini + k) % HIST_MAX), r);
    Serial.print(F("H,")); Serial.print(k + 1); Serial.print(',');
    Serial.print(r.fecha); Serial.print(','); Serial.print(r.encendido); Serial.print(',');
    Serial.print(r.durS); Serial.print(','); Serial.print(r.modo); Serial.print(',');
    Serial.print(r.nivel); Serial.print(','); Serial.print(r.total); Serial.print(',');
    Serial.print(r.hechas); Serial.print(','); Serial.print(r.exitosas); Serial.print(',');
    Serial.print(r.fin); Serial.print(','); Serial.print(r.objetivo); Serial.print(',');
    Serial.print(r.angProm); Serial.print(','); Serial.print(r.angMax); Serial.print(',');
    Serial.print(r.fRefCN / 100.0f, 2); Serial.print(','); Serial.print(r.fRealCN / 100.0f, 2); Serial.print(',');
    Serial.println(r.fMaxCN / 100.0f, 2);
  }
  Serial.println(F("#FIN_EXPORT"));
}

void sesionImprimirResumen(const char *motivo) {
  histGuardar(motivo);
  Serial.println(F("S,modo,motivo,total,hechas,exitosas,pct_exito,ang_max_prom,f_max_prom,ang_max_ses,f_max_ses,duracion_s,fres_ini_N,fres_prom_N,lat_d4_max_us"));
  Serial.print(F("S,")); Serial.print(ses.modo); Serial.print(',');
  Serial.print(motivo); Serial.print(',');
  Serial.print(ses.total); Serial.print(',');
  Serial.print(ses.hechas); Serial.print(',');
  Serial.print(ses.exitosas); Serial.print(',');
  Serial.print(sesPctExito(), 1); Serial.print(',');
  Serial.print(sesPromAngMax(), 1); Serial.print(',');
  Serial.print(sesPromFMax(), 2); Serial.print(',');
  Serial.print(ses.angMaxSes, 1); Serial.print(',');
  Serial.print(ses.fMaxSes, 2); Serial.print(',');
  Serial.print(sesDuracionS(), 1); Serial.print(',');
  Serial.print(ses.fResIni, 2); Serial.print(',');
  Serial.print(sesFResProm(), 2); Serial.print(',');
  Serial.println(est.gapD4Sesion);
}

void sesionLog() {
  if (millis() - tLogSes < periodoLog()) return;
  tLogSes = millis();
  est.nLog++;
  Serial.print(F("D,")); Serial.print(ses.tInicio ? millis() - ses.tInicio : 0); Serial.print(',');
  Serial.print(ses.modo); Serial.print(',');
  Serial.print(ses.sub == SS_ACTIVA ? det.fase : 10 + ses.sub); Serial.print(',');
  Serial.print(angFilt, 1); Serial.print(',');
  Serial.print(omegaDps, 1); Serial.print(',');
  Serial.print(fFilt, 3); Serial.print(',');
  Serial.print(lf.fRef, 2); Serial.print(',');
  Serial.print(lv.activo ? lv.refR : 0.0f, 0); Serial.print(',');
  Serial.print(velMotor, 0); Serial.print(',');
  Serial.print(pwmAct, 1); Serial.print(',');
  Serial.print(frenoAct, 0); Serial.print(',');
  Serial.print(encRecoger()); Serial.print(',');
  Serial.print(ses.hechas); Serial.print(',');
  Serial.println(ses.exitosas);
}

// Cierra la sesión, suelta el cable y muestra el resultado
void sesionTerminar(uint8_t sub, const char *motivo) {
  ses.sub = sub;
  ses.tFin = millis();
  if (motivo) { strncpy(ses.motivo, motivo, sizeof(ses.motivo) - 1); ses.motivo[sizeof(ses.motivo) - 1] = 0; }
  parSalir();
  lfBandaReposo = false;
  libIniciarSuave();
}

float suaveZ(float x) { x = constrain(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }

float fRefZona() {
  zonaAntExtra = 0.0f; zonaAlta = 0.0f;
  if (!ASISTENCIA_EXTREMOS) return F_PRE_N;
  if (!anguloOk() || !perfilValido) return F_PRE_N;
  float a = angFilt, a0 = ses.ang0;
  float sup = fminf(perfil.angMaxProm, limiteAngular() - ANG_TOL_LIMITE);
  if (sup < a0 + Z_ANCHO_BAJO_DEG + Z_ANCHO_ALTO_DEG) return F_PRE_N;
  float zB = 1.0f - suaveZ((a - a0) / Z_ANCHO_BAJO_DEG);
  float zA = suaveZ((a - (sup - Z_ANCHO_ALTO_DEG)) / Z_ANCHO_ALTO_DEG);
  float dir = cableSigno() > 0 ? 1.0f : -1.0f;
  float intencion = rc.on ? suaveZ((rc.wf - W_INTENCION_DPS) / (W_INTENCION_PLENA_DPS - W_INTENCION_DPS)) : 0.0f;
  zonaAntExtra = zA * T_ANT_EXTRA_ALTO_S * (dir * omegaFF < 0.0f ? 1.0f : -1.0f);
  zonaAlta = zA;
  return F_PRE_N + zB * intencion * F_ASIST_BAJO_N;
}

// Errores del modo usuario: interno, aviso, pausa y fin
const char TXT_TENSION_SOSTENIDA[] = "Tensión alta sostenida";
const char TXT_SIN_TENSION[] = "Cable sin tensión";
const char TXT_SENTIDO[] = "Sentido del carrete corregido";

enum : uint8_t { PZ_SIGUE, PZ_REANUDAR, PZ_FIN };

ClaseFalla claseFalla(const char *c) {
  if (!strcmp(c, "Tensión > 25 N") || !strcmp(c, "Encoder invertido")) return CF_CRITICA;
  if (!strcmp(c, "Tensión sobre el límite") || !strcmp(c, "Ángulo sobre el límite") ||
      !strcmp(c, "Ángulo bajo el mínimo")) return CF_LIMITE;
  if (!strcmp(c, "AS5600 sin comunicación") || !strcmp(c, "AS5600 sin imán") ||
      !strcmp(c, "Salto en el ángulo") || !strcmp(c, "Ángulo no válido")) return CF_SENSOR_A;
  if (!strcmp(c, "Motor sin respuesta") || !strcmp(c, "Bloqueo al soltar") ||
      !strcmp(c, TXT_TENSION_SOSTENIDA) || !strcmp(c, TXT_SIN_TENSION) || !strcmp(c, TXT_SENTIDO)) return CF_PAUSA;
  return CF_SENSOR_F;
}
bool esLimiteAngular(const char *c) {
  return !strcmp(c, "Ángulo sobre el límite") || !strcmp(c, "Ángulo bajo el mínimo");
}

const char *textoUsuario(const char *c) {
  if (!strcmp(c, "Tensión sobre el límite")) return "Fuerza muy alta: soltando";
  if (!strcmp(c, "Ángulo sobre el límite"))  return "Estira un poco el dedo";
  if (!strcmp(c, "Ángulo bajo el mínimo"))   return "Dobla un poco el dedo";
  if (!strcmp(c, TXT_TENSION_SOSTENIDA))     return "Mucha fuerza: aliviando";
  if (!strcmp(c, TXT_SIN_TENSION))           return pz.on && pz.n ? "Revisa el cable" : "Tensando el cable";
  if (!strcmp(c, "Motor sin respuesta") || !strcmp(c, "Bloqueo al soltar")) return "Motor trabado: aliviando";
  if (!strcmp(c, "Encoder invertido"))       return "Falla del motor";
  if (!strcmp(c, TXT_SENTIDO))               return "Ajustando el cable";
  if (!strcmp(c, "Tensión > 25 N"))          return "Fuerza excesiva";
  if (claseFalla(c) == CF_SENSOR_A)          return "Revisando sensor ángulo";
  return "Revisando sensor fuerza";
}

float angRef() { return angFilt + angRefOff; }

// Revisa todo durante la sesión
const char *supervisorUsuario() {
  bool fOk = fuerzaValida();
  if (fOk && (fN > F_LIMITE_ABS_N || fFilt > F_LIMITE_ABS_N)) return "Tensión > 25 N";
  if (fOk && (fFilt > F_LIMITE_OPER_N || (fN > F_LIMITE_OPER_N && fNAnt > F_LIMITE_OPER_N)))
    return "Tensión sobre el límite";
  bool sobre = false;
  if (anguloOk() && !angSaltoEvento) {
    float a = angRef();
    if (a > ANG_MAX_CRITICO) {
      bool tira = fOk && fFilt > fmaxf(lf.fRef, F_PRE_N) + F_LIM_ANG_TIRA_N;
      if (tira || a > ANG_MAX_CRITICO + ANG_MARGEN_SENSOR) { sobreTope = false; return "Ángulo sobre el límite"; }
      sobre = true;
    }
    if (a < ANG_MIN_CRITICO) return "Ángulo bajo el mínimo";
  }
  if (sobre && !sobreTope) { Serial.print(F("# Interno: lectura sobre el limite sin tirar, ang=")); Serial.println(angRef(), 1); }
  sobreTope = sobre;
  const char *b = vigilarBloqueo();
  if (b && !strcmp(b, "Encoder invertido")) return b;
  if (!fOk) return textoFallaCelda();
  if (asEstado == AS_NO_DETECTADO) return "AS5600 sin comunicación";
  if (asEstado == AS_SIN_IMAN)     return "AS5600 sin imán";
  if (angSaltoEvento)              return "Salto en el ángulo";
  if (!angValido)                  return "Ángulo no válido";
  return b;
}

bool internoTick(const char *falla, unsigned long ahora) {
  ClaseFalla cf = claseFalla(falla);
  if (!gi.t0) {
    gi.t0 = ahora; gi.tOk = 0; gi.causa = falla;
    Serial.print(F("# Interno: ")); Serial.println(falla);
  }
  if (ahora - gi.t0 >= (cf == CF_SENSOR_A ? T_INTERNO_ANG_MS : T_INTERNO_FUERZA_MS)) return false;
  rc.on = false;
  if (cf == CF_SENSOR_A) {
    float fObj = constrain(lf.fRef, F_PRE_N, F_ALIVIO_04_N);
    controlPretension(fObj, gi.tOk);
  } else {
    velPedir(0.0f, PWM_MAX_SESION);
  }
  return true;
}
void internoResuelto(unsigned long ahora) {
  if (!gi.t0) return;
  Serial.print(F("# Interno resuelto en ")); Serial.print(ahora - gi.t0); Serial.println(F(" ms"));
  gi.t0 = 0;
  lfReset(fuerzaValida() ? fFilt : F_PRE_N, F_PRE_N);
  parSalir();
}

// Pausa: el motor suelta un poco y espera a que se arregle
void pausaIniciar(const char *causa, bool enCal) {
  unsigned long t = millis();
  pz.on = true;
  pz.enCal = enCal;
  pz.causa = causa;
  pz.porAngulo = claseFalla(causa) == CF_SENSOR_A;
  pz.t0 = pz.tFalla = t;
  pz.tOk = 0;
  pz.tLimite = claseFalla(causa) == CF_LIMITE ? t : 0;
  pz.n = 0;
  pz.aliviando = false;
  pz.encIni = encRecoger();
  pz.ultBarra = -1;
  gi.t0 = 0;
  parSalir();
  rc.on = false;
  Serial.print(F("# PAUSA: ")); Serial.println(causa);
}

void pausaControl() {
  float fObj = pz.enCal ? F_PRE_CAL_N : F_PRE_N;
  if (!strcmp(pz.causa, TXT_SIN_TENSION)) {
    long rec = encRecoger() - pz.encIni;
    long tope = ENC_RECUP_MAX * (long)(1 + (millis() - pz.t0) / T_RECUP_INTENTO_MS);
    if (tope > ENC_RECUP_TOTAL) tope = ENC_RECUP_TOTAL;
    if (rec >= ENC_RECUP_TOTAL && !pz.n) { pz.n = 1; pz.ultBarra = -1; Serial.println(F("# Sin tension tras el tope de recogida: revisar el cable")); }
    bool tomar = fuerzaValida() && fFilt < fmaxf(fObj - 0.15f, F_FLOJO_N + 0.15f) && rec < tope;
    float v = fFilt < F_CONTACTO_N ? V_RECUP_TENSION : 0.5f * V_RECUP_TENSION;
    velPedir(tomar ? v : 0.0f, PWM_MAX_SESION);
    return;
  }
  long soltado = pz.encIni - encRecoger();
  bool aliviar;
  if (fuerzaValida()) {
    if (fFilt > fObj + F_PAUSA_ALIVIO_N) pz.aliviando = true;
    else if (fFilt <= fObj + 0.05f) pz.aliviando = false;
    aliviar = pz.aliviando && soltado < ENC_PAUSA_MAX;
  } else aliviar = soltado < ENC_ALIVIO_CIEGO;
  velPedir(aliviar ? -V_PAUSA_SOLTAR : 0.0f, PWM_MAX_SESION);
}

bool sinTensionTick(bool tensando, unsigned long tTensar) {
  if (!fuerzaValida()) { enFlojo = false; return false; }
  if (pz.on && !strcmp(pz.causa, TXT_SIN_TENSION)) return fFilt < F_FLOJO_N + 0.1f;
  bool flojo = fFilt < F_FLOJO_N;
  if (!flojo) { enFlojo = false; return false; }
  if (tensando) return encRecoger() - encPre0 > ENC_TENSAR_MAX || millis() - tTensar > T_TENSAR_MAX_MS;
  float k = vista == V_CALMOV ? kProvCal : kCableUso();
  if (!enFlojo) { enFlojo = true; encFlojo0 = encRecoger(); angFlojo0 = anguloOk() ? angFilt : 0.0f; tFlojo0 = millis(); }
  float porDedo = anguloOk() ? k * (angFilt - angFlojo0) : 0.0f;
  float deMas = (float)(encRecoger() - encFlojo0) - porDedo;
  return millis() - tFlojo0 >= T_FLOJO_MIN_MS && deMas > ENC_FLOJO_MAX;
}

// Decide si la pausa sigue, se reanuda o se termina
uint8_t pausaTick(const char *falla) {
  unsigned long t = millis();
  bool lim = falla && claseFalla(falla) == CF_LIMITE && !(pz.porAngulo && esLimiteAngular(falla));
  if (lim && pz.enCal && esLimiteAngular(falla)) lim = false;
  if (lim) {
    if (!pz.tLimite) pz.tLimite = t;
    if (t - pz.tLimite >= T_CONFIRMA_LIMITE_MS) { pz.on = false; return PZ_FIN; }
  } else pz.tLimite = 0;
  if (falla) {
    pz.tOk = 0;
    if (strcmp(pz.causa, falla) && !(pz.porAngulo && esLimiteAngular(falla))) {
      pz.causa = falla;
      pz.ultBarra = -1;
    }
  } else {
    if (!pz.tOk) pz.tOk = t;
    if (t - pz.tOk >= T_OK_REANUDAR_MS && t - pz.t0 >= T_PAUSA_BARRA_MS) return PZ_REANUDAR;
  }
  pausaControl();
  return PZ_SIGUE;
}

void finSeguridad(const char *causa) {
  Serial.print(F("# FIN POR SEGURIDAD: ")); Serial.println(causa);
  pararSeguro(causa);
}

// Al volver de una pausa solo se pierde la repetición a medias
void pausaReanudar() {
  unsigned long dur = millis() - pz.t0;
  pz.on = false;
  ses.msPausa += dur;
  lfReset(fuerzaValida() ? fFilt : F_PRE_N, F_PRE_N);
  parSalir();
  rc.on = false;
  if (rz.mant) rz.tMantIni += dur;
  if (ses.sub == SS_PRETENSION) { ses.tSub = millis(); encPre0 = encRecoger(); }
  enFlojo = false;
  if (ses.sub == SS_ACTIVA) {
    if (det.fase != FR_REPOSO) Serial.println(F("# Repeticion interrumpida descartada; las anteriores se conservan"));
    float intento = fmaxf(INTENTO_MIN_DEG, INTENTO_FRAC_OBJ * (ses.objetivo - ses.ang0));
    detIniciar(det, ses.ang0, UMBRAL_INICIO_DEG, UMBRAL_RETORNO_DEG, HIST_FASE_DEG, intento);
    ses.objOk = false; ses.repAfectada = false;
    ses.esperaReposo = true; ses.tReposo = 0;
  }
  Serial.print(F("# Pausa resuelta en ")); Serial.print(dur / 1000.0f, 1); Serial.println(F(" s: la sesion continua"));
}

void vigilarRango() {
  if (!perfilValido || !anguloOk() || angSaltoEvento || ses.fueraRango) return;
  if (angFilt > angAvisoRango() || angFilt < perfil.angIni - MARGEN_RANGO_DEG) {
    ses.fueraRango = true;
    Serial.print(F("# Aviso: rango calibrado superado, ang=")); Serial.println(angFilt, 1);
  }
}

// Un paso de la sesión, se llama en cada vuelta del loop
void sesionTick() {
  unsigned long ahora = millis();
  const char *falla = supervisorUsuario();
  static unsigned long tDesv = 0;
  if (!pz.on && ses.modo == 4 && ses.sub == SS_ACTIVA && parActivo && fuerzaValida() && fFilt > lf.fRef + DESV_OPER_N) {
    if (!tDesv) tDesv = millis();
    else if (millis() - tDesv >= T_DESV_OPER_MS && !falla) falla = TXT_TENSION_SOSTENIDA;
  } else if (!pz.on) tDesv = 0;
  if (pz.on && !strcmp(pz.causa, TXT_TENSION_SOSTENIDA) && !falla && fuerzaValida() && fFilt > ses.fRes + DESV_OPER_N)
    falla = TXT_TENSION_SOSTENIDA;
  if (!falla && (ses.sub == SS_PRETENSION || ses.sub == SS_ACTIVA) &&
      sinTensionTick(ses.sub == SS_PRETENSION, ses.tSub)) falla = TXT_SIN_TENSION;

  if (falla && claseFalla(falla) == CF_CRITICA) { finSeguridad(falla); return; }
  bool enCurso = ses.sub == SS_ACTIVA || ses.sub == SS_PRETENSION;
  antiInvSesion = enCurso && !pz.on && !falla;
  if (enCurso) {
    if (pz.on) {
      if (evA1 == BTN_LARGO) {
        pz.on = false;
        ses.msPausa += ahora - pz.t0;
        Serial.println(F("# Sesion terminada por el usuario (A1) en pausa"));
        sesionTerminar(SS_ABORTANDO, nullptr);
      } else {
        uint8_t r = pausaTick(falla);
        if (r == PZ_FIN) { finSeguridad(falla); return; }
        if (r == PZ_SIGUE) { sesionLog(); return; }
        pausaReanudar();
      }
    } else if (falla) {
      ClaseFalla cf = claseFalla(falla);
      tDesv = 0;
      if (cf == CF_LIMITE || cf == CF_PAUSA) { pausaIniciar(falla, false); return; }
      if (cf == CF_SENSOR_A && ses.sub == SS_ACTIVA && det.fase != FR_REPOSO) ses.repAfectada = true;
      if (internoTick(falla, ahora)) { sesionLog(); return; }
      pausaIniciar(falla, false);
      return;
    } else internoResuelto(ahora);
  }

  if (evA1 == BTN_LARGO && ses.sub != SS_ABORTANDO && ses.sub != SS_FINALIZANDO) {
    Serial.println(F("# Sesion terminada por el usuario (A1)"));
    sesionTerminar(SS_ABORTANDO, nullptr);
  }

  bool nuevaF = hxNuevoCtrl;
  bool nuevoA = asNuevo;
  if (ses.sub == SS_ACTIVA || ses.sub == SS_PRETENSION) {
    if (fuerzaValida() && fFilt > ses.fMaxSes) ses.fMaxSes = fFilt;
    if (anguloOk() && angFilt > ses.angMaxSes) ses.angMaxSes = angFilt;
  }

  switch (ses.sub) {
    case SS_PRETENSION:
      {
        bool listo = controlPretension(F_PRE_N, ses.tPreOk);
        if (!listo && ahora - ses.tSub > T_TENSAR_MAX_MS && fFilt > F_FLOJO_N) listo = true;
        if (listo) {
          lfReset(fFilt, F_PRE_N);
          ses.sub = SS_ACTIVA;
          if (!ses.tInicio) ses.tInicio = ahora;
          ses.tSub = ahora;
          Serial.println(F("# Pretension alcanzada: sesion activa"));
        }
      }
      break;

    case SS_ACTIVA: {
      vigilarRango();
      if (ses.esperaReposo && anguloOk()) {
        if (angFilt < det.ang0 + UMBRAL_INICIO_DEG) {
          if (!ses.tReposo) ses.tReposo = ahora;
          if (ahora - ses.tReposo >= T_REPOSO_VUELTA_MS) { ses.esperaReposo = false; det.ang0 = fmaxf(det.ang0Base, fminf(det.ang0, angFilt)); }
        } else ses.tReposo = 0;
      }
      if (nuevoA && !ses.esperaReposo) {
        uint8_t ev = detTick(det, angFilt, fFilt, fuerzaValida(), omegaDps);
        if (det.extInc) {
          det.extInc = false;
          ses.motivoRep = MR_EXT_INC; ses.tMotivo = millis();
          repMotivoLog(MR_EXT_INC, "sesion", det.angMax, detBajo(det), 0.0f);
        }
        if (det.fase != FR_REPOSO && !ses.objOk && det.angMax >= ses.objetivo - TOL_EXITO_DEG) {
          ses.objOk = true;
          Serial.print(F("# Objetivo alcanzado: ang=")); Serial.println(det.angMax, 1);
        }
        if (ev != ER_NADA) sesionCerrarRep(ev);
      }
      bool resist;
      if (ses.modo == 4 && cableSigno() > 0) {
        if (det.fase == FR_REPOSO) rz.on = rz.hecha = rz.mant = false;
        bool llego = !RESISTIR_SOLO_SI_OBJETIVO || det.angMax >= ses.objetivo - TOL_EXITO_DEG;
        if (!rz.on && !rz.hecha && llego && det.fase == FR_EXTENSION) {
          rz.on = true;
          rz.angMax = rz.angMin = det.angMax;
          rz.angFin = fmaxf(ses.ang0 + UMBRAL_RETORNO_DEG,
                            fminf(ses.ang0 + ZONA_FIN_RES_DEG, rz.angMax - RANGO_MIN_RES_DEG));
          rz.tMant = tMantNivel();
          rz.mant = USAR_MANTENER && rz.tMant > 0.0f;
          rz.sinSubida = false;
          rz.tMantAcum = 0.0f;
          rz.tMantIni = ahora;
          rz.tMantUs = micros();
          if (rz.mant) { Serial.print(F("# 04 mantener ")); Serial.print(rz.tMant, 1); Serial.println(F(" s")); }
        }
        if (rz.mant) {
          unsigned long tu = micros();
          float dtm = fminf((tu - rz.tMantUs) * 1e-6f, 0.05f);
          rz.tMantUs = tu;
          float fC = fuerzaControl(kCableUso());
          if (fabs(fC - ses.fRes) <= fmaxf(BANDA_MANT_MIN_N, BANDA_MANT_FRAC * ses.fRes)) rz.tMantAcum += dtm;
          bool listo = rz.tMantAcum >= rz.tMant;
          bool noAlcanza = ahora - rz.tMantIni > (unsigned long)((rz.tMant + T_MANT_ESPERA_S) * 1000.0f);
          bool seFue = anguloOk() && angFilt < rz.angMax - ANG_MANT_SALIDA_DEG;
          if (listo || noAlcanza || seFue) {
            rz.mant = false;
            rz.sinSubida = true;
            rz.angMax = rz.angMin = anguloOk() ? fminf(angFilt, rz.angMax) : rz.angMax;
            rz.angFin = fmaxf(ses.ang0 + UMBRAL_RETORNO_DEG,
                              fminf(ses.ang0 + ZONA_FIN_RES_DEG, rz.angMax - RANGO_MIN_RES_DEG));
            Serial.print(F("# 04 mantencion fin: ")); Serial.println(listo ? F("lograda") : noAlcanza ? F("sin alcanzar la fuerza") : F("el usuario estiro"));
          }
        }
        if (rz.on && !rz.mant && anguloOk() && angFilt <= rz.angFin) { rz.on = false; rz.hecha = true; }
        resist = rz.on;
        recogidaTick(resist ? 0.0f : kCableUso());
      } else {
        recogidaTick(kCableUso());
        resist = ses.modo == 4 && faseResistible() && !(rc.on && cableSigno() > 0);
      }
      ses.resistiendo = resist;
      static unsigned long tSalida = 0;
      bool bajando = !resist && parActivo && det.fase != FR_FLEXION &&
                     fFilt > F_PRE_N + BANDA_SALIDA_RES_N;
      if (resist || !parActivo) tSalida = ahora;
      if (bajando && ahora - tSalida > T_SALIDA_RES_MAX_MS) bajando = false;
      if (resist && nuevaF && lf.fRef > 0.8f * ses.fRes) { ses.repSumF += fFilt; ses.repNF++; }
      if (resist) controlOponer(nuevaF);
      else if (bajando) { lf.fRefObj = F_PRE_N; controlResistencia(nuevaF); }
      else {
        parSalir();
        float fz = fRefZona();
        avanceSueltaSiempre = ses.modo != 4;
        controlAcompanar(nuevaF, fz, G_FF, kCableUso());
        zonaAntExtra = 0.0f; zonaAlta = 0.0f;
        avanceSueltaSiempre = true;
      }
      if (ses.hechas >= ses.total) {
        Serial.println(F("# Rutina completa: liberando cable"));
        sesionTerminar(SS_FINALIZANDO, nullptr);
      }
      break;
    }

    case SS_FINALIZANDO:
    case SS_ABORTANDO: {
      uint8_t r = libTick();
      if (r == LIB_EN_CURSO) break;
      ses.libFalla = (r == LIB_FALLA);
      motorDetener();
      velReset();
      marcarSesion(false);
      if (ses.sub == SS_FINALIZANDO) {
        sesionImprimirResumen("OK");
        ses.finPag = ses.fueraRango ? 1 : 0;
        cambiar(V_SES_FIN);
      } else {
        sesionImprimirResumen("INTERRUMPIDA");
        if (ses.libFalla) avisar("Libere el cable a mano", lib.motivo, menuBase());
        else if (ses.motivo[0]) avisar(ses.motivo, "Sesión terminada", menuBase());
        else cambiar(menuBase());
      }
      return;
    }
  }
  sesionLog();
}

// Calibraciones y prueba del motor
void copiarMsg(char *dst, const char *src) { strncpy(dst, src, 27); dst[27] = 0; }

// Calibración del ángulo (2.2)
CalEncDatos ce;

void calEncMsg(const char *m, uint16_t c) { copiarMsg(ce.msg, m); ce.colorMsg = c; }

void calEncIniciar() {
  memset(&ce, 0, sizeof(ce));
  ce.estado = CE_CERO;
  calEncMsg("Listo para registrar 0°", C_GRIS);
  cambiar(V_CALENC);
}

float calEncDelta() { return envolver180(rawADeg((int32_t)asRaw - (int32_t)ce.raw0)); }

void calEncTick() {
  unsigned long ahora = millis();
  bool imanOk = asEstado == AS_CON_IMAN;
  if (!imanOk) {
    calEncMsg(asEstado == AS_SIN_IMAN ? "Sin imán: acérquelo" : "AS5600 no responde", C_ROJO);
    if (ce.estado == CE_PROMEDIANDO) ce.estado = CE_CERO;
  }
  if (evA1 == BTN_CORTO && ce.estado != CE_CERO && ce.estado != CE_LISTO) {
    ce.estado = CE_CERO;
    calEncMsg("Reiniciado: registre 0°", C_GRIS);
  }
  switch (ce.estado) {
    case CE_CERO:
      if (evA0 == BTN_CORTO && imanOk) {
        ce.estado = CE_PROMEDIANDO;
        ce.n = 0;
        ce.suma = 0.0f;
        ce.rawRef = asRaw;
        ce.minD = 1e6f;
        ce.maxD = -1e6f;
        calEncMsg("Midiendo, no se mueva", C_AMARILLO);
      }
      break;

    case CE_PROMEDIANDO:
      if (asNuevo && imanOk) {
        float d = envolver180(rawADeg((int32_t)asRaw - (int32_t)ce.rawRef));
        ce.suma += d;
        ce.minD = fminf(ce.minD, d);
        ce.maxD = fmaxf(ce.maxD, d);
        if (++ce.n >= CE_N_CERO) {
          if (ce.maxD - ce.minD > CE_QUIETO_DEG) {
            ce.estado = CE_CERO;
            calEncMsg("Se movió: repita (A0)", C_NARANJA);
          } else {
            float media = ce.suma / ce.n;
            int32_t r0 = (int32_t)ce.rawRef + (int32_t)lroundf(media * 4096.0f / 360.0f);
            ce.raw0 = (uint16_t)(((r0 % 4096) + 4096) % 4096);
            ce.estado = CE_FLEXION;
            ce.t = 0;
            calEncMsg("0° registrado", C_VERDE);
          }
        }
      }
      break;

    case CE_FLEXION:
      if (asNuevo && imanOk) {
        ce.delta = calEncDelta();
        if (fabs(ce.delta) >= CE_FLEX_MIN_DEG) {
          if (fabs(ce.delta) > CE_FLEX_MAX_DEG) {
            ce.estado = CE_CERO;
            calEncMsg("Giro incoherente: repita", C_ROJO);
          } else if (!ce.t) ce.t = ahora;
          else if (ahora - ce.t >= CE_T_CONF_MS) {
            ce.signo = ce.delta > 0 ? 1 : -1;
            ce.estado = CE_RETORNO;
            ce.t = 0;
            calEncMsg("Sentido detectado", C_VERDE);
          }
        } else ce.t = 0;
      }
      break;

    case CE_RETORNO:
      if (asNuevo && imanOk) {
        ce.delta = calEncDelta();
        if (fabs(ce.delta) <= CE_RET_TOL_DEG) {
          if (!ce.t) ce.t = ahora;
          else if (ahora - ce.t >= CE_T_CONF_MS) {
            ce.cambioPerfil = false;
            if (perfilValido && angCalValida &&
                (ce.signo != calAng.signo ||
                 fabs(envolver180(rawADeg((int32_t)ce.raw0 - (int32_t)calAng.raw0))) > CE_CAMBIO_INVALIDA_DEG)) {
              invalidarPerfil();
              ce.cambioPerfil = true;
            }
            calAng.raw0 = ce.raw0;
            calAng.signo = ce.signo;
            calAng.libre = 0;
            guardarCalAng();
            angSaltoEvento = false;
            ce.estado = CE_LISTO;
            calEncMsg(ce.cambioPerfil ? "Guardado: rehaga 2.3" : "Guardado en memoria",
                      ce.cambioPerfil ? C_NARANJA : C_VERDE);
            Serial.print(F("# Encoder calibrado: raw0=")); Serial.print(ce.raw0);
            Serial.print(F(" signo=")); Serial.println(ce.signo);
          }
        } else ce.t = 0;
      }
      break;

    case CE_LISTO:
      if (evA0 == BTN_CORTO) { curCal = 2; cambiar(V_CAL_MENU); }
      if (evA1 == BTN_CORTO) { ce.estado = CE_CERO; calEncMsg("Repetir calibración", C_GRIS); }
      break;
  }
}

// Calibración del movimiento (2.3), tres repeticiones
CalMovDatos cm;
DetRep &detCal = det;

void cmMsg(const char *m, uint16_t c) { copiarMsg(cm.msg, m); cm.colorMsg = c; cm.tMsg = millis(); }
void cmAviso(const char *m, uint16_t c) { cmMsg(m, c); cm.tAviso = millis(); }

bool tararAngulo() {
  if (!AS5600_INSTALADO || !angCalValida || !anguloOk()) return false;
  calAng.raw0 = asRaw;
  guardarCalAng();
  Serial.println(F("# Angulo tarado: posicion actual = 0"));
  return true;
}

const char *motivoNoCalMov() {
  if (!MOTOR_HABILITADO) return "Motor deshabilitado";
  if (botonStopFisico()) return "Suelte D4";
  if (!celdaCalibrada)   return "Primero calibre celda";
  if (!fuerzaValida())   return textoFallaCelda();
  if (!angCalValida)     return "Primero calibre encoder";
  if (!anguloOk())       return "AS5600 sin lectura";
  if (fabs(fFilt) > F_INICIAL_MAX_N) return "Fuerza alta: tarar";
  if (angFilt > 2.0f * ANG_INICIO_TOL) return "Estire el dedo y tare";
  if (angFilt < -2.0f * ANG_INICIO_TOL) return "Doble un poco el dedo";
  return nullptr;
}

void calMovIniciar() {
  memset(&cm, 0, sizeof(cm));
  cm.kProv = kCableUso();
  if (cm.kProv == 0.0f) cm.kProv = K_INICIAL_DEF * (CABLE_CONFIG_DEFECTO < 0 ? -1.0f : 1.0f);
  kProvCal = cm.kProv;
  cm.estado = CM_TENSANDO;
  cm.tSub = cm.t0 = millis();
  angSaltoEvento = false;
  memset(&pz, 0, sizeof(pz));
  gi.t0 = 0;
  encPre0 = encRecoger();
  enFlojo = false;
  lfReset(fFilt, F_PRE_CAL_N);
  velReset();
  cmMsg("Tensando...", C_AMARILLO);
  cambiar(V_CALMOV);
  Serial.println(F("# CALIBRACION DE MOVIMIENTO"));
  Serial.println(F("C,t_ms,fase,ang_deg,omega_dps,F_N,enc_rel"));
}

void calMovError(const char *m) {
  copiarMsg(cm.error, m);
  cm.abortar = true;
  cm.estado = CM_LIBERANDO;
  libIniciarSuave();
  cmMsg("Soltando...", C_NARANJA);
  Serial.print(F("# Calibracion de movimiento fallida: ")); Serial.println(m);
}

// Recta entre ángulo y cable, da las cuentas por grado
float regresionK(float *r2) {
  *r2 = 0.0f;
  double n = cm.nK;
  double sxy = n * cm.sxy - cm.sx * cm.sy;
  double dx = n * cm.sxx - cm.sx * cm.sx;
  double dy = n * cm.syy - cm.sy * cm.sy;
  if (n < 2 || dx <= 1e-6 || dy <= 1e-6) return 0.0f;
  double r = sxy / sqrt(dx * dy);
  *r2 = (float)(r * r);
  return (float)(sxy / dx);
}

void calMovMuestra() {
  if (!fuerzaValida() || !anguloOk()) return;
  float a = angFilt, f = fFilt;
  int b = (int)floorf(a / 5.0f);
  bool binOk = b >= 0 && b < N_BINS;
  if (detCal.fase == FR_FLEXION) {
    if (binOk) { cm.sumFlex[b] += f; cm.nFlex[b]++; }
    cm.maxFFlexRep = fmaxf(cm.maxFFlexRep, f);
  } else if (detCal.fase == FR_EXTENSION) {
    if (binOk) { cm.sumExt[b] += f; cm.nExt[b]++; }
    cm.maxFExtRep = fmaxf(cm.maxFExtRep, f);
  }
  if (detCal.fase != FR_REPOSO && f > F_FLOJO_N + 0.1f && f < F_PRE_CAL_N + BANDA_SOBRE_N) {
    double x = a, y = (double)(encRecoger() - cm.enc0);
    cm.sx += x; cm.sy += y; cm.sxx += x * x; cm.sxy += x * y; cm.syy += y * y;
    cm.nK++;
    if (cm.nK >= K_N_PROV) {
      float r2, k = regresionK(&r2);
      if (fabs(k) >= K_CABLE_MIN && fabs(k) <= K_PROV_MAX && r2 >= K_R2_PROV) { cm.kProv = k; kProvCal = k; }
    }
  }
  static unsigned long tLog = 0;
  if (millis() - tLog >= periodoLog()) {
    tLog = millis();
    Serial.print(F("C,")); Serial.print(millis() - cm.t0); Serial.print(',');
    Serial.print(detCal.fase); Serial.print(',');
    Serial.print(a, 1); Serial.print(',');
    Serial.print(omegaDps, 1); Serial.print(',');
    Serial.print(f, 3); Serial.print(',');
    Serial.println(encRecoger() - cm.enc0);
  }
}

const char *calMovCalcular() {
  PerfilMov p;
  memset(&p, 0, sizeof(p));
  p.reps = repsConfiguradas();
  p.objetivo = (uint8_t)objetivoConfigurado();
  p.angIni = cm.angIni;
  float mnMax = 1e6f, mxMax = -1e6f;
  for (uint8_t i = 0; i < CAL_REPS; i++) {
    const RepCal &r = cm.reps[i];
    p.angMaxProm += r.angMax / CAL_REPS;
    p.angMinProm += r.angMin / CAL_REPS;
    p.fMinProm   += r.fMin / CAL_REPS;
    p.fMaxProm   += r.fMax / CAL_REPS;
    p.velMaxProm += r.velMax / CAL_REPS;
    p.tFlexProm  += r.tFlex / CAL_REPS;
    p.tExtProm   += r.tExt / CAL_REPS;
    p.fMaxMax = fmaxf(p.fMaxMax, r.fMax);
    mnMax = fminf(mnMax, r.angMax);
    mxMax = fmaxf(mxMax, r.angMax);
  }
  p.angMaxMax = mxMax;
  {
    float m0 = cm.reps[0].angMax, m1 = cm.reps[1].angMax, m2 = cm.reps[2].angMax;
    p.angMaxProm = fmaxf(fminf(m0, m1), fminf(fmaxf(m0, m1), m2));
  }
  Serial.print(F("# 2.3 rango: reposo=")); Serial.print(p.angIni, 1);
  Serial.print(F(" max_mediana=")); Serial.print(p.angMaxProm, 1);
  Serial.print(F(" max_max=")); Serial.print(p.angMaxMax, 1);
  Serial.print(F(" extras=")); Serial.println(cm.extra);
  if (p.angMaxProm - p.angIni < ROM_MIN_VALIDO) return "Rango muy pequeño";
  p.consistente = (mxMax - mnMax) <= CAL_DISPERSION_MAX;
  p.angLim = fminf(p.angMaxMax + MARGEN_ANG_LIM, ANG_LIMITE_ABS);

  p.kCable = 0.0f; p.kR2 = 0.0f; p.kValido = 0;
  if (cm.nK >= K_N_MIN) {
    p.kCable = regresionK(&p.kR2);
    p.kValido = p.kCable * CABLE_SIGNO >= K_CABLE_MIN && p.kR2 >= K_R2_MIN;
    if (p.kCable * CABLE_SIGNO < 0.0f) Serial.println(F("# Aviso: K con signo contrario al montaje: no se usa"));
  }
  p.cableSigno = CABLE_SIGNO;

  if (p.cableSigno > 0) p.fResistProm = cm.sumMaxExt / CAL_REPS;
  else if (p.cableSigno < 0) p.fResistProm = cm.sumMaxFlex / CAL_REPS;
  else p.fResistProm = fmaxf(cm.sumMaxExt, cm.sumMaxFlex) / CAL_REPS;

  for (uint8_t i = 0; i < N_BINS; i++) {
    p.fFlex[i] = cm.nFlex[i] ? cm.sumFlex[i] / cm.nFlex[i] : -1.0f;
    p.fExt[i]  = cm.nExt[i]  ? cm.sumExt[i] / cm.nExt[i]   : -1.0f;
  }
  perfil = p;
  guardarPerfil();
  return nullptr;
}

void calMovImprimirPerfil() {
  Serial.println(F("# ---- Perfil de movimiento aprendido ----"));
  Serial.println(F("P,rep,ang_min,ang_max,f_min,f_max,vel_max,t_flex,t_ext"));
  for (uint8_t i = 0; i < CAL_REPS; i++) {
    const RepCal &r = cm.reps[i];
    Serial.print(F("P,")); Serial.print(i + 1); Serial.print(',');
    Serial.print(r.angMin, 1); Serial.print(','); Serial.print(r.angMax, 1); Serial.print(',');
    Serial.print(r.fMin, 2); Serial.print(','); Serial.print(r.fMax, 2); Serial.print(',');
    Serial.print(r.velMax, 0); Serial.print(','); Serial.print(r.tFlex, 2); Serial.print(',');
    Serial.println(r.tExt, 2);
  }
  Serial.print(F("# ang_ini=")); Serial.print(perfil.angIni, 1);
  Serial.print(F(" ang_max_prom=")); Serial.print(perfil.angMaxProm, 1);
  Serial.print(F(" ang_lim=")); Serial.print(perfil.angLim, 1);
  Serial.print(F(" K_c_por_deg=")); Serial.print(perfil.kCable, 2);
  Serial.print(F(" r2=")); Serial.print(perfil.kR2, 2);
  Serial.print(F(" cable=")); Serial.print(perfil.cableSigno);
  Serial.print(F(" f_resist_prom=")); Serial.println(perfil.fResistProm, 2);
  Serial.println(F("# Perfil F(ang) bin_deg,F_flex,F_ext"));
  for (uint8_t i = 0; i < N_BINS; i++) {
    if (perfil.fFlex[i] < 0 && perfil.fExt[i] < 0) continue;
    Serial.print(F("B,")); Serial.print(i * 5); Serial.print(',');
    Serial.print(perfil.fFlex[i], 2); Serial.print(','); Serial.println(perfil.fExt[i], 2);
  }
}

void calPausaIniciar(const char *falla) {
  pausaIniciar(falla, true);
  cm.encPausa = encRecoger();
  cm.angPausaOk = anguloOk() && !angSaltoEvento;
  cm.angPausa = cm.angPausaOk ? angFilt : 0.0f;
  if (cm.estado == CM_CAPTURA && detCal.fase != FR_REPOSO) cm.repAfectada = true;
  cmMsg(textoUsuario(falla), C_NARANJA);
  Serial.print(F("# 2.3 pausa: estado=")); Serial.print(cm.estado);
  Serial.print(F(" validas=")); Serial.print(cm.nValidas);
  Serial.print(F(" rep_en_curso=")); Serial.println(detCal.fase != FR_REPOSO ? 1 : 0);
}

void calMovReanudar() {
  unsigned long dur = millis() - pz.t0;
  pz.on = false;
  velReset();
  pz.reiniciarCal = false;
  cm.tSub += dur;
  if (cm.estado == CM_TENSANDO) { cm.tSub = millis(); encPre0 = encRecoger(); }
  enFlojo = false;
  lfReset(fuerzaValida() ? fFilt : F_PRE_CAL_N, F_PRE_CAL_N);
  rc.on = false;
  if (cm.estado == CM_CAPTURA) {
    bool angOk = anguloOk() && !angSaltoEvento;
    if (cm.angPausaOk && angOk) {
      float corr = (float)(encRecoger() - cm.encPausa) - cm.kProv * (angFilt - cm.angPausa);
      cm.enc0 += lroundf(corr);
      Serial.print(F("# 2.3: referencia del carrete corregida en ")); Serial.print(corr, 0); Serial.println(F(" cuentas"));
    } else if (cm.nK) {
      cm.sx = cm.sy = cm.sxx = cm.sxy = cm.syy = 0.0; cm.nK = 0;
      Serial.println(F("# 2.3: regresion de K reiniciada (sin angulo confiable en la pausa)"));
    }
    if (cm.repAfectada || detCal.fase != FR_REPOSO) {
      Serial.println(F("# 2.3: repeticion interrumpida descartada; se pide de nuevo"));
    }
    detIniciar(detCal, cm.angIni, CAL_UMBRAL_INICIO, CAL_UMBRAL_RET, HIST_FASE_DEG, CAL_INTENTO_MIN);
    cm.maxFFlexRep = cm.maxFExtRep = 0.0f;
    cm.repAfectada = false;
    cm.esperaReposo = true;
    cm.tReposo = 0;
  }
  if (cm.estado == CM_INICIAL) { cm.tSub = millis(); cm.sumIni = 0.0f; cm.nIni = 0; }
  cmMsg(cm.estado == CM_CAPTURA ? "Estira el dedo para seguir" : "Sigamos", C_VERDE);
  Serial.print(F("# 2.3: pausa resuelta en ")); Serial.print(dur / 1000.0f, 1); Serial.println(F(" s"));
}

// Si una repetición sale muy distinta a las otras, pide otra
bool calRepsRepresentativas() {
  float a[CAL_REPS];
  for (uint8_t i = 0; i < CAL_REPS; i++) a[i] = cm.reps[i].angMax - cm.angIni;
  float s0 = a[0], s1 = a[1], s2 = a[2];
  float med = fmaxf(fminf(s0, s1), fminf(fmaxf(s0, s1), s2));
  float tol = fmaxf(CAL_DISP_ABS_DEG, CAL_DISP_REL * med);
  int peor = -1; float dPeor = 0.0f;
  for (uint8_t i = 0; i < CAL_REPS; i++) {
    float d = fabs(a[i] - med);
    Serial.print(F("# 2.3 validacion rep ")); Serial.print(i + 1);
    Serial.print(F(": amplitud=")); Serial.print(a[i], 1);
    Serial.print(F(" mediana=")); Serial.print(med, 1);
    Serial.print(F(" diferencia=")); Serial.print(d, 1);
    Serial.print(F(" tolerancia=")); Serial.println(tol, 1);
    if (d > tol && d > dPeor) { dPeor = d; peor = i; }
  }
  if (peor < 0) return true;
  if (cm.extra >= CAL_EXTRA_MAX) {
    Serial.println(F("# 2.3: repeticiones dispares tras los extras: se usa la mediana"));
    return true;
  }
  for (uint8_t i = peor; i + 1 < CAL_REPS; i++) cm.reps[i] = cm.reps[i + 1];
  cm.nValidas = CAL_REPS - 1;
  cm.extra++;
  cmAviso("Una más: fue distinta", C_NARANJA);
  Serial.print(F("# 2.3: rep no representativa descartada, amplitud=")); Serial.print(a[peor], 1);
  Serial.println(F(": se pide una mas"));
  return false;
}

bool calMovSeguridad(unsigned long ahora) {
  const char *falla = supervisorUsuario();
  if (!falla && cm.estado != CM_LIBERANDO && sinTensionTick(cm.estado == CM_TENSANDO, cm.tSub)) falla = TXT_SIN_TENSION;
  if (falla && claseFalla(falla) == CF_CRITICA) { finSeguridad(falla); return true; }
  if (cm.estado == CM_LIBERANDO) return false;
  if (pz.on) {
    if (evA1 == BTN_LARGO) { pz.on = false; calMovError("Cancelada por el usuario"); return true; }
    uint8_t rr = pausaTick(falla);
    if (rr == PZ_FIN) { finSeguridad(falla); return true; }
    if (rr == PZ_SIGUE) {
      if (strcmp(cm.msg, textoUsuario(pz.causa))) cmMsg(textoUsuario(pz.causa), C_NARANJA);
      return true;
    }
    calMovReanudar();
    return true;
  }
  if (!falla) { internoResuelto(ahora); return false; }
  ClaseFalla cf = claseFalla(falla);
  if (cf == CF_SENSOR_A && cm.estado == CM_CAPTURA && detCal.fase != FR_REPOSO) cm.repAfectada = true;
  if (cf == CF_LIMITE || cf == CF_PAUSA) {
    calPausaIniciar(falla);
    return true;
  }
  if (internoTick(falla, ahora)) return true;
  calPausaIniciar(falla);
  return true;
}

void calMovTick() {
  unsigned long ahora = millis();
  if (modoUsuario) {
    if (calMovSeguridad(ahora)) return;
  } else {
    const char *falla = supervisor(true, ANG_LIMITE_ABS, F_LIMITE_SESION_N, true);
    if (falla) { pararSeguro(falla); return; }
  }
  if (evA1 == BTN_LARGO && cm.estado != CM_LIBERANDO) calMovError("Cancelada por el usuario");

  bool nuevaF = hxNuevoCtrl;
  switch (cm.estado) {
    case CM_TENSANDO: {
      bool listo = controlPretension(F_PRE_CAL_N, cm.tPreOk);
      if (!listo && ahora - cm.tSub > T_TENSAR_MAX_MS) {
        if (fFilt > F_FLOJO_N) listo = true;
        else if (!modoUsuario) { calMovError("Cable suelto"); break; }
      }
      if (listo) {
        lfReset(fFilt, F_PRE_CAL_N);
        cm.estado = CM_INICIAL;
        cm.tSub = ahora;
        cm.sumIni = 0.0f;
        cm.nIni = 0;
        cmMsg("Quieto", C_AMARILLO);
      }
      break;
    }

    case CM_INICIAL:
      controlAcompanar(nuevaF, F_PRE_CAL_N, 0.0f, 0.0f);
      if (modoUsuario && anguloOk() && angFilt < ANG_CAL_DOBLE_DEG) {
        if (strcmp(cm.msg, "Dobla el dedo un poco más")) cmMsg("Dobla el dedo un poco más", C_NARANJA);
        cm.tSub = ahora; cm.sumIni = 0.0f; cm.nIni = 0;
        break;
      }
      if (anguloOk() && angFilt > ANG_REPOSO_CAL_MAX) {
        if (strcmp(cm.msg, "Estira el dedo y espera")) cmMsg("Estira el dedo y espera", C_NARANJA);
        cm.tSub = ahora; cm.sumIni = 0.0f; cm.nIni = 0;
        break;
      }
      if (anguloOk() && fabs(omegaDps) > 3.0f * W_QUIETO_DPS) {
        cm.tSub = ahora; cm.sumIni = 0.0f; cm.nIni = 0;
      }
      if (modoUsuario && strcmp(cm.msg, "Quieto")) cmMsg("Quieto", C_AMARILLO);
      if (asNuevo && anguloOk()) { cm.sumIni += angFilt; cm.nIni++; }
      if (ahora - cm.tSub >= T_INICIAL_PROM_MS && cm.nIni > 5) {
        cm.angIni = cm.sumIni / cm.nIni;
        cm.enc0 = encRecoger();
        detIniciar(detCal, cm.angIni, CAL_UMBRAL_INICIO, CAL_UMBRAL_RET, HIST_FASE_DEG, CAL_INTENTO_MIN);
        cm.estado = CM_CAPTURA;
        cm.tSub = ahora;
        cmMsg(IND_LARGO[IND_DOBLE], indColor(IND_DOBLE));
        Serial.print(F("# Angulo inicial=")); Serial.println(cm.angIni, 1);
      }
      break;

    case CM_CAPTURA: {
      controlAcompanar(nuevaF, F_PRE_CAL_N, G_FF_CAL, cm.kProv);
      if (cm.esperaReposo) {
        if (anguloOk() && angFilt < cm.angIni + CAL_REPOSO_MAX_DEG) {
          if (!cm.tReposo) cm.tReposo = ahora;
          if (ahora - cm.tReposo >= T_REPOSO_VUELTA_MS) {
            cm.esperaReposo = false;
            detIniciar(detCal, cm.angIni, CAL_UMBRAL_INICIO, CAL_UMBRAL_RET, HIST_FASE_DEG, CAL_INTENTO_MIN);
            if (angFilt > cm.angIni - 5.0f) detCal.ang0 = angFilt;
            cmAviso("Sigamos", C_VERDE);
          }
        } else cm.tReposo = 0;
        break;
      }
      if (asNuevo) {
        calMovMuestra();
        if (detCal.fase != FR_REPOSO)
          detCal.umbRet = fmaxf(CAL_UMBRAL_RET, CAL_RET_FRAC * (detCal.angMax - detCal.ang0));
        uint8_t ev = detTick(detCal, angFilt, fFilt, fuerzaValida(), omegaDps);
        if (detCal.extInc) {
          detCal.extInc = false;
          cmAviso(MR_LARGO[MR_EXT_INC], C_NARANJA);
          repMotivoLog(MR_EXT_INC, "2.3", detCal.angMax, detBajo(detCal), 0.0f);
        }
        if (ev != ER_NADA) {
          float dur = detCal.rTFlex + detCal.rTExt;
          bool durOk = dur * 1000.0f >= CAL_REP_T_MIN_MS && dur * 1000.0f <= CAL_REP_T_MAX_MS;
          if (ev == ER_VALIDA && durOk && cm.repAfectada) {
            cm.nDescartadas++;
            cmAviso("Repite: se perdió lectura", C_NARANJA);
            repMotivoLog(MR_INCOMPLETO, "2.3 lectura interrumpida", detCal.rAngMax, detCal.ang0 + detCal.umbIntento, dur);
          } else if (ev == ER_VALIDA && durOk) {
            RepCal &r = cm.reps[cm.nValidas];
            r.angMin = cm.angIni;
            r.angMax = detCal.rAngMax;
            r.fMin = detCal.rFMin;
            r.fMax = detCal.rFMax;
            r.velMax = detCal.rVelMax;
            r.tFlex = detCal.rTFlex;
            r.tExt = detCal.rTExt;
            cm.sumMaxFlex += cm.maxFFlexRep;
            cm.sumMaxExt += cm.maxFExtRep;
            cm.nValidas++;
            char b[28], n[10];
            dtostrf(r.angMax, 1, 0, n);
            snprintf(b, sizeof(b), "✓ %s°", n);
            cmAviso(b, C_VERDE);
            Serial.print(F("# 2.3 rep valida ")); Serial.print(cm.nValidas);
            Serial.print(F(": min=")); Serial.print(cm.angIni, 1);
            Serial.print(F(" max=")); Serial.print(r.angMax, 1);
            Serial.print(F(" amplitud=")); Serial.print(r.angMax - cm.angIni, 1);
            Serial.print(F(" dur_s=")); Serial.print(dur, 2);
            Serial.print(F(" vel_max=")); Serial.println(r.velMax, 0);
          } else {
            float amp = detCal.rAngMax - cm.angIni;
            bool ruido = ev != ER_VALIDA && amp < CAL_UMBRAL_INICIO + 4.0f;
            if (!ruido) {
              cm.nDescartadas++;
              uint8_t m = ev != ER_VALIDA ? MR_FLEXION : (dur * 1000.0f < CAL_REP_T_MIN_MS ? MR_RAPIDO : MR_LENTO);
              cmAviso(MR_LARGO[m], C_NARANJA);
              repMotivoLog(m, "2.3", detCal.rAngMax, detCal.ang0 + detCal.umbIntento, dur);
            }
            Serial.print(F("# 2.3 rep no usada: amplitud=")); Serial.print(amp, 1);
            Serial.print(F(" deg, duracion=")); Serial.print(dur, 2);
            Serial.println(ruido ? F(" s (ignorada: muy chica)") : F(" s"));
          }
          cm.maxFFlexRep = cm.maxFExtRep = 0.0f;
          cm.repAfectada = false;
          if (angFilt > cm.angIni - 5.0f && angFilt < cm.angIni + CAL_REPOSO_MAX_DEG) detCal.ang0 = angFilt;
          if (cm.nValidas >= CAL_REPS && calRepsRepresentativas()) {
            cm.estado = CM_LIBERANDO;
            libIniciarSuave();
            cmMsg("Listo ✓", C_VERDE);
          }
        }
      }
      if (cm.estado == CM_CAPTURA && ahora - cm.tAviso > T_AVISO_CAL_MS) {
        uint8_t i = indicacion(detCal, detCal.ang0 + detCal.umbIntento + 8.0f);
        const char *m = IND_LARGO[i];
        uint16_t c = indColor(i);
        if (modoUsuario && anguloOk() && angFilt < ANG_CAL_DOBLE_DEG) { m = "Dobla el dedo un poco más"; c = C_NARANJA; }
        if (strcmp(cm.msg, m)) cmMsg(m, c);
      }
      if (cm.estado == CM_CAPTURA && ahora - cm.tSub > CAL_T_MAX_MS) calMovError("Tiempo máximo agotado");
      break;
    }

    case CM_LIBERANDO: {
      uint8_t r = libTick();
      if (r == LIB_EN_CURSO) break;
      motorDetener();
      velReset();
      if (cm.abortar) {
        if (r == LIB_FALLA) avisar("Libere el cable a mano", lib.motivo, menuCal());
        else avisar("Calibración no guardada", cm.error, menuCal());
        return;
      }
      const char *err = calMovCalcular();
      if (err) { avisar("Calibración fallida", err, menuCal()); return; }
      calMovImprimirPerfil();
      ajustarObjetivo();
      if (r == LIB_FALLA) Serial.println(F("# Aviso: la liberacion final no se completo"));
      pagCalFin = 0;
      cambiar(V_CALMOV_FIN);
      return;
    }
  }
}

// Prueba del motor: suelta un poco, recoge un poco y revisa el encoder
PruebaMotor pm;
uint8_t resPrueba = RP_NO_HECHA;

void pmMsg(const char *m, uint16_t c) { copiarMsg(pm.msg, m); pm.colorMsg = c; }

void pruebaEntrar() {
  memset(&pm, 0, sizeof(pm));
  pm.estado = PM_LISTO;
  pmMsg("A0 para iniciar la prueba", C_GRIS);
  cambiar(V_PRUEBA_MOTOR);
}

const char *motivoNoPrueba() {
  if (!MOTOR_HABILITADO) return "Motor deshabilitado";
  if (botonStopFisico()) return "Suelte D4";
  if (!ENCODER_INSTALADO) return "Encoder no instalado";
  if (!fuerzaValida()) return "Sin celda: no es segura";
  if (fFilt > F_PRUEBA_MAX_N) return "Tensión alta: suelte";
  return nullptr;
}

void pruebaTick() {
  unsigned long ahora = millis();
  if (pm.estado == PM_LISTO || pm.estado == PM_FIN) {
    motorPedir(0);
    if (evA0 == BTN_CORTO) {
      const char *m = motivoNoPrueba();
      if (m) { pmMsg(m, C_ROJO); return; }
      pm.estado = PM_SOLTAR;
      pm.t = ahora;
      pm.enc0 = leerCuentasMotor();
      pm.dSoltar = pm.dRecoger = 0;
      pmMsg("Probando...", C_AMARILLO);
    }
    if (evA1 == BTN_CORTO) cambiar(V_COMPONENTES);
    return;
  }
  if (!fuerzaValida() || fFilt > F_PRUEBA_MAX_N) {
    motorDetener();
    pm.estado = PM_FIN;
    resPrueba = RP_FALLA;
    pmMsg("Abortada: tensión/celda", C_ROJO);
    return;
  }
  switch (pm.estado) {
    case PM_SOLTAR:
      motorPedir(-(float)PWM_PRUEBA);
      if (ahora - pm.t >= T_PRUEBA_PULSO_MS) {
        pm.dSoltar = leerCuentasMotor() - pm.enc0;
        pm.vSoltar = pm.dSoltar * 1000.0f / T_PRUEBA_PULSO_MS;
        pm.estado = PM_PAUSA;
        pm.t = ahora;
      }
      break;
    case PM_PAUSA:
      motorPedir(0);
      if (ahora - pm.t >= T_PRUEBA_PAUSA_MS) {
        pm.estado = PM_RECOGER;
        pm.t = ahora;
        pm.enc0 = leerCuentasMotor();
      }
      break;
    case PM_RECOGER:
      motorPedir((float)PWM_PRUEBA);
      if (ahora - pm.t >= T_PRUEBA_PULSO_MS) {
        motorDetener();
        pm.dRecoger = leerCuentasMotor() - pm.enc0;
        pm.vRecoger = pm.dRecoger * 1000.0f / T_PRUEBA_PULSO_MS;
        pm.estado = PM_FIN;
        bool mueveS = labs(pm.dSoltar) >= ENC_PRUEBA_MIN;
        bool mueveR = labs(pm.dRecoger) >= ENC_PRUEBA_MIN;
        if (!mueveS && !mueveR) {
          resPrueba = RP_FALLA;
          pmMsg("Sin respuesta: motor/enc.", C_ROJO);
        } else if (!mueveS || !mueveR) {
          resPrueba = RP_FALLA;
          pmMsg("Bloqueo en un sentido", C_ROJO);
        } else if ((pm.dSoltar > 0) == (pm.dRecoger > 0)) {
          resPrueba = RP_FALLA;
          pmMsg("Encoder incoherente", C_ROJO);
        } else {
          int8_t s = (pm.dRecoger > 0 ? 1 : -1) * sentidoCarrete;
          pm.signoCorregido = (s != encSigno);
          if (pm.signoCorregido) {
            encSigno = s;
            velEncPrev = encRecoger();
            Serial.print(F("# Signo del encoder corregido en RAM: fije ENC_SIGNO_RECOGER = "));
            Serial.println(s);
          }
          encoderVisto = true;
          resPrueba = RP_OK;
          pmMsg(pm.signoCorregido ? "OK (signo corregido)" : "OK: motor y encoder", C_VERDE);
        }
        Serial.print(F("# Prueba motor: d_soltar=")); Serial.print(pm.dSoltar);
        Serial.print(F(" d_recoger=")); Serial.print(pm.dRecoger);
        Serial.print(F(" v_soltar_cps=")); Serial.print(pm.vSoltar, 0);
        Serial.print(F(" v_recoger_cps=")); Serial.println(pm.vRecoger, 0);
      }
      break;
  }
}

// Herramientas y parada
// Motor manual (administrador)
EstadoManual manEstado = MAN_DETENIDO;
bool manBloqueo = false;
int8_t manDir = 1;
unsigned long tPulsacion = 0, tLogManual = 0;

void manualReiniciar() {
  manEstado = MAN_DETENIDO;
  manBloqueo = false;
  tPulsacion = 0;
}

void procesarManual() {
  if (evA1 == BTN_CORTO) manDir = -manDir;
  bool a = mantiene(btnA0) || a0SostenidoPc();
  if (!a) {
    motorPedir(0);
    manEstado = MAN_DETENIDO;
    manBloqueo = false;
    tPulsacion = 0;
    return;
  }
  if (manBloqueo) { motorPedir(0); return; }
  if (!tPulsacion) tPulsacion = millis();
  if (millis() - tPulsacion > MANUAL_MAX_CONTINUO_MS) {
    manBloqueo = true; manEstado = MAN_TIEMPO; motorPedir(0);
    return;
  }
  bool fOk = fuerzaValida();
  if (fOk && fN >= F_LIMITE_ABS_N) { manEstado = MAN_LIMITE; motorPedir(0); return; }
  if (manDir > 0) {
    if (!fOk && !RECOGER_MANUAL_SIN_CELDA) { manEstado = MAN_SIN_CELDA; motorPedir(0); return; }
    if (fOk && fN >= F_LIMITE_BANCO_N)     { manEstado = MAN_LIMITE;    motorPedir(0); return; }
  }
  if (motorSinAvance()) {
    manBloqueo = true; manEstado = MAN_SIN_AVANCE; motorPedir(0);
    Serial.print(F("# MANUAL sin avance: pwm=")); Serial.print(NIVELES_PWM_MANUAL[nivelPwmManual]);
    Serial.print(F(" F_N=")); Serial.println(fuerzaValida() ? fN : NAN, 2);
    return;
  }
  manEstado = manDir > 0 ? MAN_RECOGIENDO : MAN_SOLTANDO;
  motorPedir(manDir * (float)NIVELES_PWM_MANUAL[nivelPwmManual]);
}

void logManual() {
  if (pwmAct == 0.0f || millis() - tLogManual < 100) return;
  tLogManual = millis();
  Serial.print(F("M,")); Serial.print(millis()); Serial.print(',');
  Serial.print(pwmAct, 1); Serial.print(',');
  Serial.print(leerCuentasMotor()); Serial.print(',');
  if (fuerzaValida()) Serial.println(fN, 3); else Serial.println(F("nan"));
}

uint8_t faseParada = P_ESPERA_D4;
unsigned long tD4Suelto = 0, tReposo = 0;
bool reposoMedido = false, esperarSoltarD4 = false;
unsigned long tD4Mant = 0, tRecoger = 0;
char motivoManual[28] = "", msgRecoger[28] = "";

// Parada con D4: para todo y deja listo para soltar el cable
void pararSeguro(const char *causa) {
  motorCorteInmediato();
  velReset();
  lib.activo = false;
  parActivo = false;
  recogiendoConD4 = false;
  soltandoEnParada = false;
  bool porD4 = strcmp(causa, "Botón D4") == 0;
  if (!porD4) tStopDetectUs = micros();
  bool enSesion = (vista == V_SESION), enCal = (vista == V_CALMOV);
  bool emergencia = porD4 || !strcmp(causa, "Botón PC");
  bool retener = emergencia && enSesion && modoUsuario &&
                 (ses.sub == SS_ACTIVA || ses.sub == SS_PRETENSION);
  if (pz.on && enSesion) ses.msPausa += millis() - pz.t0;
  pz.on = false;
  gi.t0 = 0;
  antiInvSesion = false;
  paradaEnclavada = true;
  stopPendiente = false;
  copiarMsg(causaParada, causa);
  sesRetenida = retener;
  tParadaIni = millis();
  if (enSesion && !retener) {
    if (!ses.tFin) ses.tFin = millis();
    sesionImprimirResumen("PARADA");
  }
  if (retener) Serial.println(F("# Parada de emergencia: la sesion queda retenida"));
  if (enCal) Serial.println(F("# Calibracion de movimiento interrumpida (no se guardo)"));
  if ((enSesion && !retener) || enCal) marcarSesion(false);
  cambiar(V_STOP);
  faseParada = P_ESPERA_D4;
  tD4Suelto = 0;
  reposoMedido = false;
  tReposo = 0;
  motivoManual[0] = 0;
  msgRecoger[0] = 0;
  tD4Mant = 0;
  esperarSoltarD4 = false;
  uint32_t lat = micros() - tStopDetectUs;
  est.latCorteUs = porD4 ? lat : 0;
  Serial.print(F("# PARADA: ")); Serial.println(causaParada);
}

bool ajIni = false;
long ajEnc0 = 0;
unsigned long tAj0 = 0;
void ajusteInicioEmpezar() {
  ajIni = true; ajEnc0 = encRecoger(); tAj0 = millis();
  velReset();
}
bool ajusteInicioTick() {
  if (!ajIni) return false;
  long soltado = ajEnc0 - encRecoger();
  bool sigue = fuerzaValida() && fFilt > F_INICIO_OBJ_N && soltado < ENC_INICIO_MAX &&
               millis() - tAj0 < T_INICIO_MAX_MS &&
               (soltado > 0 || fFilt > F_INICIO_OBJ_N + F_INICIO_TOL_N);
  if (sigue) { velPedir(-V_INICIO_SOLTAR, PWM_COMODO_MAX); return true; }
  velPedir(0.0f, PWM_COMODO_MAX);
  velReset();
  ajIni = false;
  Serial.print(F("# Ajuste de inicio: solto=")); Serial.print(soltado);
  Serial.print(F(" F=")); Serial.println(fuerzaValida() ? fFilt : -1.0f, 2);
  return false;
}

Vista comodoVuelta = V_CALMOV_PREP;
bool confortCal = false;
long comEnc0 = 0, comPasoObj = 0;
int8_t comDir = 0, comPresDir = 0;
bool comBloq = false, comCont = false, comPaso = false, comCombo = false;
unsigned long tComPres = 0, tComPaso = 0, tComAmbos = 0;
char comMsg[28] = "";

// Ponte cómodo: A0 recoge y A1 suelta de a poco
void comodoEntrar(Vista vuelta) {
  comodoVuelta = vuelta;
  d4Listo = false;
  comEnc0 = encRecoger();
  comDir = comPresDir = 0;
  comBloq = comCont = comPaso = comCombo = false;
  tComPres = tComPaso = tComAmbos = 0;
  comMsg[0] = 0;
  velReset();
  Serial.println(F("# Ponte comodo: ajuste del cable"));
  cambiar(V_COMODO);
}
long comodoDesp() { return encRecoger() - comEnc0; }
long comodoLim()  { return (long)(CUENTAS_VUELTA * VUELTAS_COMODO); }
void comodoBloquear(const char *m) {
  comBloq = true; comPaso = false;
  velPedir(0.0f, PWM_COMODO_MAX);
  copiarMsg(comMsg, m);
  Serial.print(F("# Ponte comodo: ")); Serial.println(m);
}
bool comodoPuede(int8_t d) {
  long desp = comodoDesp(), lim = comodoLim();
  if (fuerzaValida() && fN >= F_LIMITE_ABS_N) { comodoBloquear("Tensión excesiva"); return false; }
  if (d > 0) {
    if (!fuerzaValida()) { comodoBloquear("Sin lectura de fuerza"); return false; }
    if (fFilt >= F_COMODO_MAX_N) { comodoBloquear("Cable firme ✓"); return false; }
    if (desp >= lim) { comodoBloquear("Máximo para recoger"); return false; }
  } else if (desp <= -lim) { comodoBloquear("Máximo para soltar"); return false; }
  return true;
}
void comodoTick() {
  unsigned long ahora = millis();
  if (ajIni) {
    if (ajusteInicioTick()) { if (strcmp(comMsg, "Ajustando la tensión...")) copiarMsg(comMsg, "Ajustando la tensión..."); return; }
    comMsg[0] = 0;
    if (comodoVuelta == V_CONFORT) { confortCal = false; cambiar(V_CONFORT); }
    else if (modoUsuario) { confortCal = true; cambiar(V_CONFORT); }
    else { curCmPrep = 0; cambiar(V_CALMOV_PREP); }
    return;
  }
  bool a0 = mantiene(btnA0) || a0SostenidoPc();
  bool a1 = mantiene(btnA1);
  if (d4Listo) {
    comCont = comPaso = false; comPresDir = 0;
    velPedir(0.0f, PWM_COMODO_MAX);
    if (botonStopFisico()) return;
    d4Listo = false;
    velReset();
    Serial.print(F("# Ponte comodo: listo (D4), desplazamiento=")); Serial.println(comodoDesp());
    comCombo = a0 || a1;
    ajusteInicioEmpezar();
    return;
  }
  if (a0 && a1) { velPedir(0.0f, PWM_COMODO_MAX); comCont = comPaso = false; comPresDir = 0; comCombo = true; return; }
  if (comCombo) {
    if (!a0 && !a1) comCombo = false;
    velPedir(0.0f, PWM_COMODO_MAX);
    return;
  }
  int8_t d = a0 ? 1 : (a1 ? -1 : 0);
  if (d && d != comPresDir) {
    comPresDir = d; tComPres = ahora; comCont = false; comBloq = false; comMsg[0] = 0;
  }
  if (!d && comPresDir) {
    if (!comCont && !comBloq && ahora - tComPres < T_MANT_MOVER_MS && comodoPuede(comPresDir)) {
      comPasoObj = encRecoger() + comPresDir * COMODO_PASO;
      long lim = comodoLim();
      comPasoObj = constrain(comPasoObj, comEnc0 - lim, comEnc0 + lim);
      comPaso = true; tComPaso = ahora; comDir = comPresDir;
    }
    comPresDir = 0; comCont = false;
  }
  if (d && !comBloq && ahora - tComPres >= T_MANT_MOVER_MS) { comCont = true; comPaso = false; comDir = d; }

  if (comCont && d) {
    if (!comodoPuede(d)) return;
    float x = constrain((ahora - tComPres - T_MANT_MOVER_MS) / (float)T_COMODO_RAMPA_MS, 0.0f, 1.0f);
    velPedir(d * (V_COMODO_MIN + (V_COMODO_MAX - V_COMODO_MIN) * x), PWM_COMODO_MAX);
    return;
  }
  if (comPaso) {
    long e = comPasoObj - encRecoger();
    if (labs(e) <= 3 || ahora - tComPaso > 800 || !comodoPuede(comDir)) {
      comPaso = false;
      velPedir(0.0f, PWM_COMODO_MAX);
      return;
    }
    float v = constrain(KP_COMODO * e, -V_COMODO_MIN * 1.5f, V_COMODO_MIN * 1.5f);
    if (fabs(v) < V_COMODO_MIN * 0.6f) v = (e > 0 ? 1 : -1) * V_COMODO_MIN * 0.6f;
    velPedir(v, PWM_COMODO_MAX);
    return;
  }
  velPedir(0.0f, PWM_COMODO_MAX);
}

// Revisa que recoger de verdad tense el cable, si no, lo da vuelta
struct { long sPrev, sPrev2, s0; float aPrev, aPrev2, a0, f0, fMin, fMax; bool aPrevOk, aPrev2Ok, a0Ok, hayPrev, hayPrev2, ini;
         uint8_t n, votos; unsigned long tHx, tEspera;
         bool sondeo, sondeoHecho; long sSond, sondeoMax; float aSond; unsigned long tSond; } sent;

void sentidoReiniciar() { sent.n = 0; sent.hayPrev = sent.hayPrev2 = false; sent.ini = false; sent.votos = 0; sent.sondeo = false; }

void sentidoInvertir() {
  sentidoCarrete = -sentidoCarrete;
  motorCorteInmediato();
  velEncPrev = -velEncPrev; velMotor = -velMotor;
  encPre0 = -encPre0; encFlojo0 = -encFlojo0; pz.encIni = -pz.encIni;
  lib.encR0 = -lib.encR0; lib.sUlt = -lib.sUlt;
  ajEnc0 = -ajEnc0; comEnc0 = -comEnc0; comPasoObj = -comPasoObj;
  cm.enc0 = -cm.enc0; cm.encPausa = -cm.encPausa;
  velReset();
  segInit = false; admTH = 0;
  rc.on = false;
  sentidoReiniciar();
  sent.tEspera = millis();
  Serial.print(F("# Sentido del carrete dado vuelta, ahora=")); Serial.println(sentidoCarrete);
  if (vista == V_CALMOV) { cm.sx = cm.sy = cm.sxx = cm.sxy = cm.syy = 0.0; cm.nK = 0; }
  if (pz.on) { pz.encIni = encRecoger(); pz.n = 0; pz.t0 = millis(); pz.ultBarra = -1; }
  else if (vista == V_CALMOV) calPausaIniciar(TXT_SENTIDO);
  else if (vista == V_SESION && (ses.sub == SS_PRETENSION || ses.sub == SS_ACTIVA)) pausaIniciar(TXT_SENTIDO, false);
}

bool sentidoVigilar() {
  if (!modoUsuario) return false;
  switch (vista) {
    case V_COMODO: case V_CONFORT: case V_CALMOV: case V_SESION: return true;
    case V_STOP: return liberandoDesdeParada || soltandoEnParada;
    default: return false;
  }
}

bool sentidoSondeo() {
  bool angOk = anguloOk() && !angSaltoEvento;
  bool enRecuperacion = pz.on && !strcmp(pz.causa, TXT_SIN_TENSION) && pz.n;
  if (sent.sondeo) {
    long soltado = sent.sSond - encRecoger();
    if (fFilt > 0.45f && soltado >= ENC_SENTIDO_MIN) {
      Serial.print(F("# Sondeo, el cable se tenso al soltar ")); Serial.println(soltado);
      sent.sondeo = false;
      sentidoInvertir();
      return true;
    }
    bool movio = !angOk || fabs(angFilt - sent.aSond) > 2.0f * ANG_SENTIDO_QUIETO;
    if (!enRecuperacion || movio) {
      sent.sondeo = false;
      velReset();
      return false;
    }
    if (soltado >= sent.sondeoMax || millis() - sent.tSond > T_SONDEO_MAX_MS) {
      sent.sondeo = false; sent.sondeoHecho = true;
      velReset();
      Serial.println(F("# Sondeo sin tension, el sentido queda igual"));
      return false;
    }
    velPedir(-V_SONDEO_SENTIDO, PWM_MAX_SESION);
    return true;
  }
  if (fFilt >= 0.15f) { sent.sondeoHecho = false; return false; }
  if (!enRecuperacion || !angOk || sent.sondeoHecho || fabs(omegaDps) > 10.0f) return false;
  long rec = encRecoger() - pz.encIni;
  sent.sondeo = true;
  sent.aSond = angFilt;
  sent.sSond = encRecoger();
  sent.sondeoMax = constrain(2 * rec + 400, (long)ENC_SONDEO_SENTIDO, ENC_SONDEO_MAX);
  sent.tSond = millis();
  Serial.print(F("# Sondeo de sentido, recogio ")); Serial.print(rec); Serial.println(F(" sin tension"));
  velPedir(-V_SONDEO_SENTIDO, PWM_MAX_SESION);
  return true;
}

void sentidoTick() {
  if (!REVISAR_SENTIDO || !sentidoVigilar() || !encoderVisto) { sentidoReiniciar(); return; }
  if (millis() - sent.tEspera < T_SENTIDO_ESPERA_MS) { sentidoReiniciar(); return; }
  if (!fuerzaValida()) { sentidoReiniciar(); return; }
  if (sentidoSondeo()) return;
  if (hxUltimoMs == sent.tHx) return;
  sent.tHx = hxUltimoMs;
  long sC = encRecoger();
  bool aCOk = anguloOk() && !angSaltoEvento;
  float aC = aCOk ? angFilt : 0.0f, fC = fFilt;
  bool evaluar = false;
  long s0 = 0, s1 = 0; float a0 = 0.0f, a1 = 0.0f, f0 = 0.0f, fMin = 0.0f, fMax = 0.0f; bool okA = false;
  if (sent.ini) {
    sent.n++;
    sent.fMin = fminf(sent.fMin, fC); sent.fMax = fmaxf(sent.fMax, fC);
    if (sent.n >= 5) {
      evaluar = true;
      s0 = sent.s0; a0 = sent.a0; f0 = sent.f0; fMin = sent.fMin; fMax = sent.fMax;
      s1 = sent.sPrev2; a1 = sent.aPrev2; okA = sent.a0Ok && sent.aPrev2Ok;
      sent.ini = false;
    }
  }
  if (!sent.ini && sent.hayPrev2) {
    sent.ini = true; sent.n = 0;
    sent.s0 = sent.sPrev2; sent.a0 = sent.aPrev2; sent.a0Ok = sent.aPrev2Ok;
    sent.f0 = fC; sent.fMin = sent.fMax = fC;
  }
  sent.sPrev2 = sent.sPrev; sent.aPrev2 = sent.aPrev; sent.aPrev2Ok = sent.aPrevOk; sent.hayPrev2 = sent.hayPrev;
  sent.sPrev = sC; sent.aPrev = aC; sent.aPrevOk = aCOk; sent.hayPrev = true;
  if (!evaluar || !okA) return;
  float ds = (float)(s1 - s0);
  float da = a1 - a0;
  float dF = fC - f0;
  if (fabs(ds) < ENC_SENTIDO_MIN || fMax > F_SENTIDO_MAX) return;

  float k = vista == V_CALMOV ? (kProvCal != 0.0f ? fabs(kProvCal) : K_INICIAL_DEF) : (kCableUso() != 0.0f ? fabs(kCableUso()) : K_INICIAL_DEF);
  int8_t voto = 0;
  if (fMin >= F_SENTIDO_TENSO) {
    float sBien = ds - k * da, sReves = -ds - k * da;
    bool claro = fabs(sBien) >= 0.4f * fabs(k * da) + ENC_SENTIDO_MIN && (sBien > 0.0f) != (sReves > 0.0f);
    if (claro && fabs(dF) >= F_SENTIDO_MARGEN) voto = ((dF > 0.0f) == (sBien > 0.0f)) ? 1 : -1;
  } else if (f0 < 0.2f && fC > 0.45f && fabs(da) < ANG_SENTIDO_QUIETO) {
    voto = ds > 0.0f ? 1 : -1;
  }
  if (voto > 0) sent.votos = 0;
  else if (voto < 0) {
    sent.votos++;
    Serial.print(F("# Sentido raro ")); Serial.print(sent.votos);
    Serial.print(F(" ds=")); Serial.print(ds, 0); Serial.print(F(" da=")); Serial.print(da, 1);
    Serial.print(F(" dF=")); Serial.println(dF, 2);
    if (sent.votos >= N_VOTOS_SENTIDO + (sentidoCarrete < 0 ? 2 : 0)) sentidoInvertir();
  }
}

unsigned long tCeldaNeg = 0;
void celdaCeroTick() {
  if (!modoUsuario || !fuerzaValida() || !celdaCalibrada || fabs(velMotor) > 30.0f || fFilt > -0.12f) { tCeldaNeg = 0; return; }
  if (!tCeldaNeg) tCeldaNeg = millis();
  if (millis() - tCeldaNeg < 1500) return;
  Serial.print(F("# Celda marcaba ")); Serial.print(fFilt, 2); Serial.println(F(" N con el cable suelto, cero corregido (solo RAM)"));
  hxTara += (int32_t)lroundf(fFilt * hxCuentasPorN);
  fFiltInit = false;
  tCeldaNeg = 0;
}

// Diagnóstico para el PC cada 50 ms
bool diagOn = false;
unsigned long tDiag = 0;
void diagTick() {
  if (!diagOn) return;
  unsigned long t = millis();
  if (t - tDiag < (espejoActivo ? 100UL : 50UL)) return;
  tDiag = t;
  uint8_t estado = vista == V_CALMOV ? cm.estado : (vista == V_SESION ? ses.sub : 0);
  uint8_t fase = vista == V_CALMOV ? detCal.fase : (vista == V_SESION ? det.fase : 0);
  float k = vista == V_CALMOV ? kProvCal : kCableUso();
  Serial.print(F("Z,")); Serial.print(t); Serial.print(',');
  Serial.print(vista); Serial.print(','); Serial.print(estado); Serial.print(','); Serial.print(fase); Serial.print(',');
  Serial.print(anguloOk() ? angFilt : -999.0f, 1); Serial.print(','); Serial.print(omegaDps, 0); Serial.print(',');
  Serial.print(fFilt, 2); Serial.print(','); Serial.print(fCtrlUlt, 2); Serial.print(','); Serial.print(lf.fRef, 2); Serial.print(',');
  Serial.print(encRecoger()); Serial.print(','); Serial.print(velMotor, 0); Serial.print(',');
  Serial.print(lv.activo ? lv.ref : 0.0f, 0); Serial.print(','); Serial.print(lv.activo ? lv.refR : 0.0f, 0); Serial.print(',');
  Serial.print(lv.activo ? lv.ff : 0.0f, 0); Serial.print(','); Serial.print(pwmAct, 0); Serial.print(',');
  Serial.print(rc.on ? 1 : 0); Serial.print(','); Serial.print(k, 1); Serial.print(',');
  Serial.print(sentidoCarrete); Serial.print(','); Serial.print(pz.on ? 1 : 0); Serial.print(',');
  Serial.print(sent.votos); Serial.print(','); Serial.print(sent.sondeo ? 1 : 0); Serial.print(',');
  Serial.print(est.hzLoop, 0); Serial.print(','); Serial.println(est.loopMaxUs / 1000.0f, 1);
}

// Después de D4 se puede seguir la sesión o terminarla
void sesionContinuar() {
  if (soltandoEnParada) { soltandoEnParada = false; velReset(); motorDetener(); }
  ses.msPausa += millis() - tParadaIni;
  paradaEnclavada = false;
  sesRetenida = false;
  msgRecoger[0] = 0;
  ses.sub = SS_PRETENSION;
  ses.tSub = millis();
  encPre0 = encRecoger();
  enFlojo = false;
  ses.tPreOk = 0;
  parActivo = false;
  rc.on = false;
  lfReset(fFilt, F_PRE_N);
  velReset();
  rzReset();
  memset(&pz, 0, sizeof(pz));
  gi.t0 = 0;
  float intento = fmaxf(INTENTO_MIN_DEG, INTENTO_FRAC_OBJ * (ses.objetivo - ses.ang0));
  detIniciar(det, ses.ang0, UMBRAL_INICIO_DEG, UMBRAL_RETORNO_DEG, HIST_FASE_DEG, intento);
  Serial.println(F("# Sesion continuada por el usuario tras la parada"));
  cambiar(V_SESION);
}
void sesionTerminarRetenida() {
  if (soltandoEnParada) { soltandoEnParada = false; velReset(); motorDetener(); }
  ses.msPausa += millis() - tParadaIni;
  if (!ses.tFin) ses.tFin = millis();
  sesionImprimirResumen("PARADA");
  marcarSesion(false);
  paradaEnclavada = false;
  sesRetenida = false;
  ses.finPag = ses.fueraRango ? 1 : 0;
  Serial.println(F("# Sesion terminada por el usuario tras la parada"));
  cambiar(V_SES_FIN);
}

void procesarParada() {
  unsigned long ahora = millis();
  if (!reposoMedido) {
    if (fabs(velMotor) < V_MIN_MOV_CPS) {
      if (!tReposo) tReposo = ahora;
      else if (ahora - tReposo >= 50) {
        reposoMedido = true;
        est.reposoMs = (long)((micros() - tStopDetectUs) / 1000UL) - 50;
        if (strcmp(causaParada, "Botón D4") == 0) {
          Serial.print(F("# RS9 deteccion_max_us=")); Serial.print(est.gapD4Max);
          Serial.print(F(" corte=en_la_deteccion enclavado_us=")); Serial.print(est.latCorteUs);
          Serial.print(F(" reposo_carrete_ms=")); Serial.println(est.reposoMs);
        }
      }
    } else tReposo = 0;
  }

  bool d4 = botonStopFisico();

  if (faseParada == P_RECOGIENDO) {
    const char *fin = nullptr;
    if (!d4) fin = "Recogida detenida";
    else if (!fuerzaValida()) fin = "Celda no válida";
    else if (fFilt >= F_PRE_N) fin = "Cable recogido ✓";
    else if (anguloOk() && perfilValido && angFilt > perfil.angIni + ANG_RECOGER_MAX) fin = "El dedo se flexiona";
    else if (ahora - tRecoger > T_RECOGER_D4_MAX_MS) fin = "Tiempo máximo";
    if (fin) {
      recogiendoConD4 = false;
      velReset();
      motorDetener();
      faseParada = P_LIBERADO;
      esperarSoltarD4 = d4;
      copiarMsg(msgRecoger, fin);
      Serial.print(F("# Recogida con D4: ")); Serial.println(fin);
      return;
    }
    velPedir(V_RECOGER_D4, PWM_MAX_SESION);
    return;
  }

  if (d4) {
    if (soltandoEnParada) { soltandoEnParada = false; velReset(); motorDetener(); }
    if (faseParada == P_LIBERADO || faseParada == P_MANUAL) {
      if (esperarSoltarD4) return;
      if (!tD4Mant) tD4Mant = ahora;
      else if (!modoUsuario && ahora - tD4Mant >= T_D4_RECOGER_MS && MOTOR_HABILITADO &&
               fuerzaValida() && fFilt < F_PRE_N) {
        faseParada = P_RECOGIENDO;
        recogiendoConD4 = true;
        tRecoger = ahora;
        msgRecoger[0] = 0;
        velReset();
        Serial.println(F("# Recogiendo cable con D4 mantenido"));
      }
      return;
    }
    liberandoDesdeParada = false;
    lib.activo = false;
    faseParada = P_ESPERA_D4;
    tD4Suelto = 0;
    return;
  }
  tD4Mant = 0;
  esperarSoltarD4 = false;

  switch (faseParada) {
    case P_ESPERA_D4:
      if (!tD4Suelto) tD4Suelto = ahora;
      else if (ahora - tD4Suelto >= T_D4_SUELTO_MS) {
        if (!MOTOR_HABILITADO) { faseParada = P_MANUAL; copiarMsg(motivoManual, "Motor deshabilitado"); }
        else if (!fuerzaValida()) { faseParada = P_MANUAL; copiarMsg(motivoManual, textoFallaCelda()); }
        else if (fFilt <= F_FLOJO_N) faseParada = P_LIBERADO;
        else {
          libIniciar();
          liberandoDesdeParada = true;
          faseParada = P_LIBERANDO;
          Serial.println(F("# Liberando cable tras la parada"));
        }
      }
      break;
    case P_LIBERANDO: {
      uint8_t r = libTick();
      if (r == LIB_EN_CURSO) break;
      liberandoDesdeParada = false;
      motorDetener();
      if (r == LIB_OK) { faseParada = P_LIBERADO; Serial.println(F("# Cable liberado")); }
      else { faseParada = P_MANUAL; copiarMsg(motivoManual, lib.motivo); }
      break;
    }
    case P_LIBERADO:
    case P_MANUAL:
      if (faseParada == P_LIBERADO) {
        bool tira = fuerzaValida() && fFilt > (soltandoEnParada ? F_SIGUE_OFF_N : F_SIGUE_ON_N);
        if (tira && MOTOR_HABILITADO) {
          if (!soltandoEnParada) Serial.println(F("# Soltando: el usuario estira el dedo"));
          soltandoEnParada = true;
          float v = -KP_SIGUE * (fFilt - F_PRE_N) + vSigueExtension();
          velPedir(constrain(v, -V_SIGUE_MAX, 0.0f), PWM_MAX_SESION);
        } else if (soltandoEnParada) { soltandoEnParada = false; velReset(); motorDetener(); }
      }
      if (faseParada == P_MANUAL && evA1 == BTN_CORTO) {
        tD4Suelto = ahora - T_D4_SUELTO_MS;
        faseParada = P_ESPERA_D4;
      }
      if (sesRetenida) {
        if (evA0 == BTN_CORTO) {
          const char *m = motivoNoSesion(ses.modo);
          if (m) { copiarMsg(msgRecoger, m); Serial.print(F("# Aun no se puede continuar: ")); Serial.println(m); }
          else { sesionContinuar(); return; }
        }
        if (evA1 == BTN_LARGO) { sesionTerminarRetenida(); return; }
        break;
      }
      if (evA0 == BTN_LARGO) {
        if (soltandoEnParada) { soltandoEnParada = false; velReset(); motorDetener(); }
        paradaEnclavada = false;
        Serial.println(F("# Rearmado por el usuario"));
        cambiar(menuBase());
      }
      break;
  }
}

// Interfaz gráfica 160x128
char *fmtNum(char *b, float v, uint8_t dec) {
  if (!isfinite(v)) { strcpy(b, "--"); return b; }
  dtostrf(v, 1, dec, b);
  return b;
}

void uiTexto(int16_t x, int16_t y, const char *t, uint16_t c, uint16_t bg) {
  screen.textoFondo(x, y, t, c, bg, 1, 0);
}

void uiTextoDer(int16_t xd, int16_t y, const char *t, uint16_t c, uint16_t bg,
                uint8_t tam, uint8_t ancho) {
  uint8_t g = contarGlifos(t);
  if (ancho < g) ancho = g;
  char b[44];
  uint8_t pad = ancho - g;
  if (pad > 20) pad = 20;
  memset(b, ' ', pad);
  strncpy(b + pad, t, sizeof(b) - pad - 1);
  b[sizeof(b) - 1] = 0;
  screen.textoFondo(xd - (int16_t)(pad + g) * 6 * tam, y, b, c, bg, tam, 0);
}

void uiTextoCentro(int16_t xc, int16_t y, const char *t, uint16_t c, uint16_t bg, uint8_t tam) {
  int16_t w = contarGlifos(t) * 6 * tam;
  screen.textoFondo(xc - w / 2, y, t, c, bg, tam, 0);
}

void uiMarco(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c, uint8_t g) {
  for (uint8_t i = 0; i < g; i++) screen.drawRect(x + i, y + i, w - 2 * i, h - 2 * i, c);
}

void uiEncabezado(const char *t, uint16_t acento) {
  screen.fillScreen(C_FONDO);
  screen.fillRect(0, 0, 160, 14, C_PANEL);
  screen.fillRect(0, 0, 3, 14, acento);
  screen.textoFondo(7, 3, t, C_BLANCO, C_PANEL, 1, 0);
  screen.drawFastHLine(0, 14, 160, acento);
}

void uiLeyenda(int16_t x, int16_t y, const char *t, uint16_t bg) {
  const char *d4 = strstr(t, "D4");
  if (!d4) { screen.textoFondo(x, y, t, C_BLANCO, bg, 1, 0); return; }
  char pre[32];
  size_t n = d4 - t;
  if (n > sizeof(pre) - 1) n = sizeof(pre) - 1;
  memcpy(pre, t, n);
  pre[n] = 0;
  screen.textoFondo(x, y, pre, C_BLANCO, bg, 1, 0);
  screen.textoFondo(x + contarGlifos(pre) * 6, y, d4, C_ROJO, bg, 1, 0);
}

void uiPie1(const char *t) {
  screen.fillRect(0, 115, 160, 13, C_PIE);
  screen.drawFastHLine(0, 115, 160, C_MAGENTA_OSC);
  uiLeyenda(2, 118, t, C_PIE);
}

void uiPie2(const char *l1, const char *l2) {
  screen.fillRect(0, 105, 160, 23, C_PIE);
  screen.drawFastHLine(0, 105, 160, C_MAGENTA_OSC);
  uiLeyenda(3, 108, l1, C_PIE);
  uiLeyenda(3, 118, l2, C_PIE);
}

void uiBarraDin(int16_t x, int16_t y, int16_t wTot, int16_t h, float frac,
                uint16_t color, uint16_t fondo, BarraCache &bc) {
  if (!isfinite(frac)) frac = 0.0f;
  frac = constrain(frac, 0.0f, 1.0f);
  int16_t w = (int16_t)(frac * wTot + 0.5f);
  if (bc.w < 0 || color != bc.c) {
    screen.fillRect(x, y, w, h, color);
    screen.fillRect(x + w, y, wTot - w, h, fondo);
  } else if (w > bc.w) screen.fillRect(x + bc.w, y, w - bc.w, h, color);
  else if (w < bc.w) screen.fillRect(x + w, y, bc.w - w, h, fondo);
  bc.w = w;
  bc.c = color;
}

char *fmtFuerzaTile(char *b, float v) {
  char n[12];
  if (!isfinite(v)) { strcpy(b, "--"); return b; }
  if (v < 0.0f) v = 0.0f;
  snprintf(b, 12, "%sN", fmtNum(n, v, v < 9.995f ? 2 : 1));
  return b;
}

void uiLinea(uint8_t i, const char *t, uint16_t c) {
  screen.textoFondo(6, 19 + 12 * i, t, c, C_FONDO, 1, 25);
}

void uiOpcion(int16_t x, int16_t y, int16_t w, int16_t h, const char *t, bool sel, uint16_t cTexto) {
  uint16_t fondo = sel ? C_SEL_FONDO : C_FONDO;
  screen.fillRect(x + 2, y + 2, w - 4, h - 4, fondo);
  uiMarco(x, y, w, h, sel ? C_AMARILLO : C_MAGENTA, 2);
  uiTextoCentro(x + w / 2, y + (h - 8) / 2, t, sel ? C_AMARILLO : cTexto, fondo, 1);
}

void uiOpcionValor(int16_t x, int16_t y, int16_t w, int16_t h, const char *t,
                   const char *val, bool sel, uint16_t cVal) {
  uint16_t fondo = sel ? C_SEL_FONDO : C_FONDO;
  screen.fillRect(x + 2, y + 2, w - 4, h - 4, fondo);
  uiMarco(x, y, w, h, sel ? C_AMARILLO : C_MAGENTA, 2);
  uiTexto(x + 8, y + (h - 8) / 2, t, sel ? C_AMARILLO : C_BLANCO, fondo);
  if (val) uiTextoDer(x + w - 7, y + (h - 16) / 2, val, sel ? C_AMARILLO : cVal, fondo, 2, 0);
}

void uiTile(int16_t x, int16_t y, int16_t w, int16_t h, const char *etiqueta) {
  screen.drawRect(x, y, w, h, C_MAGENTA);
  uiTexto(x + 4, y + 3, etiqueta, C_GRIS, C_FONDO);
}

const int32_t SIN_DATO = -2147483647;
int32_t cacheUI[8];
BarraCache bcA = {-1, 0}, bcB = {-1, 0}, bcCal = {-1, 0};
int32_t escCalAnt = -1, marcasCalAnt[3] = {-1, -1, -1};
void reiniciarCaches() {
  for (uint8_t i = 0; i < 8; i++) cacheUI[i] = SIN_DATO;
  bcA.w = bcB.w = -1;
}
// Solo redibuja si el dato cambió, así no parpadea
bool cambio(uint8_t i, int32_t v) {
  if (cacheUI[i] == v) return false;
  cacheUI[i] = v;
  return true;
}

struct Capsula { float x0, y0, x1, y1, r; };
const Capsula DEDOS[5] = {
  {18, 46, 8, 28, 5.0f},
  {24, 32, 20, 8, 5.0f},
  {32, 30, 34, 5, 5.0f},
  {40, 32, 48, 10, 5.0f},
  {46, 38, 58, 22, 4.5f}
};

bool dentroMano(float x, float y) {
  float dx = (x - 32.0f) / 15.5f, dy = (y - 46.0f) / 17.0f;
  if (dx * dx + dy * dy <= 1.0f) return true;
  for (uint8_t i = 0; i < 5; i++) {
    const Capsula &c = DEDOS[i];
    float vx = c.x1 - c.x0, vy = c.y1 - c.y0;
    float t = ((x - c.x0) * vx + (y - c.y0) * vy) / (vx * vx + vy * vy);
    t = constrain(t, 0.0f, 1.0f);
    float px = c.x0 + t * vx - x, py = c.y0 + t * vy - y;
    if (px * px + py * py <= c.r * c.r) return true;
  }
  return false;
}

void dibujarMano(int16_t ox, int16_t oy) {
  for (int16_t j = 0; j < 64; j++) {
    int16_t i = 0;
    while (i < 64) {
      while (i < 64 && !dentroMano(i + 0.5f, j + 0.5f)) i++;
      int16_t desde = i;
      while (i < 64 && dentroMano(i + 0.5f, j + 0.5f)) i++;
      if (i > desde) screen.fillRect(ox + desde, oy + j, i - desde, 1, C_MAGENTA);
    }
  }
  screen.drawLine(ox + 21, oy + 9, ox + 24, oy + 33, C_AMARILLO);
  screen.drawLine(ox + 24, oy + 33, ox + 30, oy + 60, C_AMARILLO);
  screen.fillCircle(ox + 24, oy + 33, 3, C_BLANCO);
  screen.fillCircle(ox + 24, oy + 33, 1, C_MAGENTA);
}

const uint8_t N_MENU = 2;
const char *const MENU_L1[] = {"Componentes", "Calibración"};
const char *const MENU_L2[] = {"", ""};

void dibujarOpcionUsr(uint8_t i) {
  bool sel = curUsr == i;
  uint16_t fondo = sel ? C_SEL_FONDO : C_FONDO;
  if (i < 2) {
    int16_t x = i ? 82 : 4, y = 17, w = 74, h = 46;
    screen.fillRect(x + 2, y + 2, w - 4, h - 4, fondo);
    uiMarco(x, y, w, h, sel ? C_AMARILLO : C_MAGENTA, 2);
    uiTextoCentro(x + w / 2, y + 5, i ? "04" : "03", sel ? C_AMARILLO : C_MAGENTA, fondo, 2);
    uiTextoCentro(x + w / 2, y + 24, i ? "Ejercicio" : "Movimiento", sel ? C_AMARILLO : C_BLANCO, fondo, 1);
    uiTextoCentro(x + w / 2, y + 33, i ? "de fuerza" : "asistido", sel ? C_AMARILLO : C_GRIS, fondo, 1);
  } else {
    screen.fillRect(6, 70, 148, 12, fondo);
    uiMarco(4, 68, 152, 16, sel ? C_AMARILLO : C_MAGENTA, 2);
    uiTexto(10, 72, "Configurar movimiento", sel ? C_AMARILLO : C_BLANCO, fondo);
  }
}

void dibujarCajaMenu(uint8_t i, bool sel) {
  int16_t x = (i % 2) ? 82 : 4, y = 24, w = 74, h = 70;
  uint16_t fondo = sel ? C_SEL_FONDO : C_FONDO;
  screen.fillRect(x + 2, y + 2, w - 4, h - 4, fondo);
  uiMarco(x, y, w, h, sel ? C_AMARILLO : C_MAGENTA, 2);
  char num[4];
  snprintf(num, sizeof(num), "0%u", (unsigned)(i + 1));
  uiTextoCentro(x + w / 2, y + 14, num, sel ? C_AMARILLO : C_MAGENTA, fondo, 2);
  uint16_t ct = sel ? C_AMARILLO : C_BLANCO;
  if (MENU_L2[i][0]) {
    uiTextoCentro(x + w / 2, y + 40, MENU_L1[i], ct, fondo, 1);
    uiTextoCentro(x + w / 2, y + 49, MENU_L2[i], sel ? C_AMARILLO : C_GRIS, fondo, 1);
  } else {
    uiTextoCentro(x + w / 2, y + 44, MENU_L1[i], ct, fondo, 1);
  }
}

const char *const COMP_NOM[] = {"CELDA", "AS5600", "MOTOR"};
const char *const COMP_ICONO[] = {"F", "θ", "M"};
const char *const COMP_CHIP[3][3] = {
  {"Detec", "Calib", "Datos"}, {"Conex", "Imán", "Campo"}, {"Habil", "Encod", "Test"}
};

void dibujarTarjetaComp(uint8_t k) {
  int16_t y = 17 + 23 * k;
  screen.drawRect(4, y, 152, 21, C_MAGENTA);
  screen.fillRect(7, y + 3, 13, 15, C_PANEL);
  uiTextoCentro(14, y + 7, COMP_ICONO[k], C_MAGENTA, C_PANEL, 1);
  uiTexto(24, y + 3, COMP_NOM[k], C_BLANCO, C_FONDO);
  for (uint8_t c = 0; c < 3; c++) uiTexto(24 + c * 43 + 7, y + 12, COMP_CHIP[k][c], C_GRIS, C_FONDO);
}

void chipColor(uint8_t k, uint8_t c, uint16_t color) {
  screen.fillRect(24 + c * 43, 17 + 23 * k + 13, 5, 5, color);
}

void dibujarBotonesComp() {
  uiOpcion(4, 87, 88, 17, "Probar motor", curComp == 0, C_BLANCO);
  uiOpcion(94, 87, 62, 17, "Herram.", curComp == 1, C_BLANCO);
}

void datoComponentes(uint8_t k) {
  char b[16], n[12];
  int16_t y = 17 + 23 * k;
  if (k == 0) {
    EstadoHX e = estadoHX();
    chipColor(0, 0, e != HX_SIN_DATOS ? C_VERDE : C_ROJO);
    chipColor(0, 1, celdaCalibrada ? C_VERDE : C_NARANJA);
    chipColor(0, 2, e == HX_OK ? C_VERDE : (e == HX_INDETERMINADO ? C_NARANJA : C_ROJO));
    if (fuerzaValida()) snprintf(b, sizeof(b), "%s N", fmtNum(n, fFilt, 2));
    else strcpy(b, e == HX_SIN_DATOS ? "sin datos" : "--");
    uiTextoDer(152, y + 3, b, fuerzaValida() ? C_BLANCO : C_ROJO, C_FONDO, 1, 9);
  } else if (k == 1) {
    bool det = asEstado != AS_NO_DETECTADO, iman = asEstado == AS_CON_IMAN;
    chipColor(1, 0, det ? C_VERDE : C_ROJO);
    chipColor(1, 1, iman ? C_VERDE : (det ? C_ROJO : C_GRIS_OSC));
    uint16_t cc = C_GRIS_OSC;
    if (iman) cc = (asStatus & 0x18) ? C_NARANJA : C_VERDE;
    chipColor(1, 2, cc);
    if (anguloOk()) snprintf(b, sizeof(b), "%s°", fmtNum(n, angFilt, 1));
    else if (iman) snprintf(b, sizeof(b), "crudo %s°", fmtNum(n, asRawDeg(), 0));
    else strcpy(b, det ? "sin imán" : "no responde");
    uiTextoDer(152, y + 3, b, iman ? C_BLANCO : C_ROJO, C_FONDO, 1, 11);
  } else {
    chipColor(2, 0, MOTOR_HABILITADO ? C_VERDE : C_ROJO);
    uint16_t ce = C_GRIS_OSC;
    if (resPrueba == RP_FALLA) ce = C_ROJO;
    else if (resPrueba == RP_OK || encoderVisto) ce = C_VERDE;
    chipColor(2, 1, ce);
    chipColor(2, 2, resPrueba == RP_OK ? C_VERDE : (resPrueba == RP_FALLA ? C_ROJO : C_GRIS_OSC));
    bool mov = fabs(velMotor) > V_MIN_MOV_CPS || pwmAct != 0.0f;
    uiTextoDer(152, y + 3, !MOTOR_HABILITADO ? "deshabil." : (mov ? "en mov." : "detenido"),
               mov ? C_AMARILLO : C_BLANCO, C_FONDO, 1, 9);
  }
}

const char *const HERR_NOM[] = {"AS5600: detalle", "Celda: lectura y tara", "Mover motor (manual)", "Rendimiento RS1/RS9"};
const char *const CAL_NOM[] = {"Celda de carga", "Encoder AS5600", "Movimiento"};

void dibujarOpcionHerr(uint8_t i) { uiOpcion(4, 17 + 22 * i, 152, 20, HERR_NOM[i], curHerr == i, C_BLANCO); }

void dibujarOpcionCal(uint8_t i) {
  bool sel = curCal == i;
  int16_t y = 17 + 30 * i;
  uint16_t fondo = sel ? C_SEL_FONDO : C_FONDO;
  screen.fillRect(6, y + 2, 148, 23, fondo);
  uiMarco(4, y, 152, 27, sel ? C_AMARILLO : C_MAGENTA, 2);
  char num[4];
  snprintf(num, sizeof(num), "2.%u", (unsigned)(i + 1));
  screen.textoFondo(10, y + 6, num, sel ? C_AMARILLO : C_MAGENTA, fondo, 2, 0);
  uiTexto(52, y + 5, CAL_NOM[i], sel ? C_AMARILLO : C_BLANCO, fondo);
  const char *est; uint16_t c;
  if (i == 0)      { est = celdaCalibrada ? "Calibrada ✓" : "Sin calibrar"; c = celdaCalibrada ? C_VERDE : C_NARANJA; }
  else if (i == 1) { est = angCalValida ? "Calibrado ✓" : "Sin calibrar"; c = angCalValida ? C_VERDE : C_NARANJA; }
  else if (perfilValido) { est = "Aprendido ✓"; c = C_VERDE; }
  else { est = angCalValida ? "Sin calibrar" : "Requiere 2.2"; c = C_NARANJA; }
  uiTexto(52, y + 15, est, c, fondo);
}

void dibujarOpcionManual(uint8_t i) {
  char b[12];
  if (i == 0) {
    snprintf(b, sizeof(b), "%u%%", (unsigned)NIVELES_PWM_MANUAL[nivelPwmManual]);
    uiOpcionValor(4, 18, 152, 24, "PWM manual", b, curManual == 0, C_BLANCO);
  } else uiOpcion(4, 46, 152, 24, "Mover motor", curManual == 1, C_BLANCO);
}

void dibujarOpcionCmPrep(uint8_t i) {
  if (i == 0) uiOpcion(4, 66, 74, 20, "Comenzar", curCmPrep == 0, C_VERDE);
  else uiOpcion(82, 66, 74, 20, "Tarar", curCmPrep == 1, C_BLANCO);
}

void uiFila(uint8_t i, const char *t, const char *val, bool sel, uint16_t cTexto) {
  int16_t y = 37 + 17 * i;
  uint16_t fondo = sel ? C_SEL_FONDO : C_FONDO;
  screen.fillRect(6, y + 2, 148, 12, fondo);
  uiMarco(4, y, 152, 16, sel ? C_AMARILLO : C_MAGENTA, 2);
  uiTexto(10, y + 4, t, sel ? C_AMARILLO : cTexto, fondo);
  if (val) uiTextoDer(150, y + 4, val, sel ? C_AMARILLO : C_BLANCO, fondo, 1, 0);
}

void dibujarOpcionPrep(uint8_t i) {
  char b[20], n[8];
  bool sel = curPrep == i;
  switch (i) {
    case 0: uiFila(0, "Iniciar", "→", sel, C_VERDE); break;
    case 1:
      if (modoPrep == 3) {
        snprintf(b, sizeof(b), "%u", (unsigned)REPS_OPCIONES[idxReps]);
        uiFila(1, "Reps", b, sel, C_BLANCO);
      } else {
        snprintf(b, sizeof(b), "%u · %s N", (unsigned)(nivelRes + 1), fmtNum(n, fResCalculada(nivelRes), 1));
        uiFila(1, "Nivel", b, sel, C_BLANCO);
      }
      break;
    case 2:
      snprintf(b, sizeof(b), "%u°", (unsigned)ANG_OPCIONES[idxAng]);
      uiFila(2, "Objetivo", b, sel, C_BLANCO);
      break;
    default: uiFila(3, "Tarar", nullptr, sel, C_BLANCO); break;
  }
}

// Dibuja la pantalla completa al entrar
void dibujarVista() {
  char b[32], n[12], m[12];
  switch (vista) {
    case V_BIENVENIDA:
      screen.fillScreen(C_FONDO);
      dibujarMano(48, 4);
      screen.fillRect(8, 82, 22, 2, C_MAGENTA);
      screen.fillRect(130, 82, 22, 2, C_MAGENTA);
      uiTextoCentro(80, 71, "JIMMY", C_BLANCO, C_FONDO, 3);
      uiTextoCentro(80, 99, "¡Bienvenido!", C_AMARILLO, C_FONDO, 1);
      uiPie1("Presione A0 para continuar");
      break;

    case V_INICIO:
      screen.fillScreen(C_FONDO);
      dibujarMano(2, 8);
      uiTextoCentro(116, 22, "JIMMY", C_BLANCO, C_FONDO, 2);
      screen.fillRect(92, 42, 48, 2, C_MAGENTA);
      uiTextoCentro(116, 50, "Guante de", C_GRIS, C_FONDO, 1);
      uiTextoCentro(116, 60, "rehabilitación", C_GRIS, C_FONDO, 1);
      screen.fillRect(6, 78, 148, 16, C_SEL_FONDO);
      uiMarco(4, 76, 152, 20, C_AMARILLO, 2);
      uiTextoCentro(80, 82, "Comenzar ejercicios", C_AMARILLO, C_SEL_FONDO, 1);
      barraAdmin = -1;
      uiPie2("A0:Comenzar", "A0+A1 3 s: admin");
      break;

    case V_USUARIO:
      uiEncabezado("MIS EJERCICIOS", C_MAGENTA);
      for (uint8_t i = 0; i < 2; i++) dibujarOpcionUsr(i);
      if (!movUsuarioOk) uiTexto(6, 90, "Configure el movimiento", C_NARANJA, C_FONDO);
      uiPie1("A0:OK  A1:Mover  D4:STOP");
      break;

    case V_MENU:
      screen.fillScreen(C_FONDO);
      uiTextoCentro(80, 4, "J I M M Y", C_BLANCO, C_FONDO, 1);
      if (curMenu >= N_MENU) curMenu = 0;
      for (uint8_t i = 0; i < N_MENU; i++) dibujarCajaMenu(i, i == curMenu);
      uiPie2("A0:Elegir A1:Mover D4:STOP", "A0+A1 3 s: modo usuario");
      break;

    case V_COMPONENTES:
      uiEncabezado("01 COMPONENTES", C_MAGENTA);
      for (uint8_t k = 0; k < 3; k++) dibujarTarjetaComp(k);
      dibujarBotonesComp();
      uiPie2("A0:Elegir  A1:Mover", "A1(m):Menú  D4:STOP");
      break;

    case V_PRUEBA_MOTOR:
      uiEncabezado("PRUEBA DEL MOTOR", C_MAGENTA);
      uiTexto(6, 18, "Suelta y recoge 0,15 s a", C_GRIS, C_FONDO);
      uiTexto(6, 27, "PWM bajo. Sin el dedo y", C_GRIS, C_FONDO);
      uiTexto(6, 36, "con el cable libre.", C_GRIS, C_FONDO);
      screen.drawFastHLine(4, 46, 152, C_MAGENTA_OSC);
      uiPie2("A0:Iniciar  A1:Volver", "A1(m):Menú  D4:STOP");
      break;

    case V_HERRAMIENTAS:
      uiEncabezado("HERRAMIENTAS", C_MAGENTA);
      for (uint8_t i = 0; i < 4; i++) dibujarOpcionHerr(i);
      uiPie2("A0:Elegir  A1:Mover", "A1(m):Menú  D4:STOP");
      break;

    case V_DIAG_AS:
      uiEncabezado("AS5600 · DETALLE", C_MAGENTA);
      uiPie2("A0:Cero relat. A1:Volver", "A1(m):Menú  D4:STOP");
      break;

    case V_DIAG_CELDA:
      uiEncabezado("CELDA · LECTURA EN VIVO", C_MAGENTA);
      uiPie2("A0:Tara rápida A1:Volver", "A1(m):Menú  D4:STOP");
      break;

    case V_MANUAL_CFG:
      uiEncabezado("MOVER MOTOR (MANUAL)", C_MAGENTA);
      dibujarOpcionManual(0);
      dibujarOpcionManual(1);
      uiTexto(6, 76, "Herramienta de pruebas:", C_GRIS, C_FONDO);
      uiTexto(6, 86, "sin el dedo o con", C_GRIS, C_FONDO);
      uiTexto(6, 95, "supervisión directa.", C_GRIS, C_FONDO);
      uiPie2("A0:Elegir  A1:Mover", "A1(m):Menú  D4:STOP");
      break;

    case V_MANUAL:
      uiEncabezado("MOTOR MANUAL", C_MAGENTA);
      uiPie2("A0(m):Mover A1:Sentido", "A1(m):Menú  D4:STOP");
      break;

    case V_RENDIMIENTO:
      uiEncabezado("RENDIMIENTO RS1 / RS9", C_MAGENTA);
      uiPie2("A0:Reiniciar  A1:Volver", "A1(m):Menú  D4:STOP");
      break;

    case V_CAL_MENU:
      uiEncabezado("02 CALIBRACIÓN", C_MAGENTA);
      for (uint8_t i = 0; i < 3; i++) dibujarOpcionCal(i);
      uiPie2("A0:Elegir  A1:Mover", "A1(m):Menú  D4:STOP");
      break;

    case V_CALENC:
      uiEncabezado("2.2 CALIBRAR ENCODER", C_MAGENTA);
      screen.drawRect(4, 28, 152, 26, C_MAGENTA);
      uiTexto(8, 58, "Ángulo", C_GRIS, C_FONDO);
      uiTexto(92, 58, "Campo", C_GRIS, C_FONDO);
      screen.drawRect(4, 85, 152, 9, C_MAGENTA_OSC);
      break;

    case V_CALMOV_PREP:
      uiEncabezado(modoUsuario ? "MOVIMIENTO" : "2.3 MOVIMIENTO", C_MAGENTA);
      uiTile(4, 28, 74, 32, "Ángulo");
      uiTile(82, 28, 74, 32, "Fuerza");
      dibujarOpcionCmPrep(0);
      dibujarOpcionCmPrep(1);
      uiPie1("A0:OK  A1:Mover  D4:STOP");
      break;

    case V_CALMOV:
      uiEncabezado(modoUsuario ? "MOVIMIENTO" : "2.3 MOVIMIENTO", C_MAGENTA);
      uiTile(4, 44, 74, 30, "Ángulo");
      uiTile(82, 44, 74, 30, "Fuerza");
      screen.drawRect(4, 82, 152, 12, C_MAGENTA);
      bcCal.w = -1; escCalAnt = -1; marcasCalAnt[0] = marcasCalAnt[1] = marcasCalAnt[2] = -1;
      uiPie1("A1(m):Cancelar  D4:STOP");
      break;

    case V_CALMOV_FIN:
      if (modoUsuario) {
        uiEncabezado("LISTO", C_VERDE);
        snprintf(b, sizeof(b), "%s°", fmtNum(n, perfil.angMaxProm - perfil.angIni, 0));
        uiTextoCentro(80, 36, b, C_VERDE, C_FONDO, 3);
        uiTextoCentro(80, 66, "de movimiento", C_GRIS, C_FONDO, 1);
        uiPie1("A0:Continuar");
        break;
      }
      if (pagCalFin == 0) {
        uiEncabezado("MOVIMIENTO APRENDIDO", C_VERDE);
        if (perfil.consistente) uiTexto(6, 17, "✓ Guardado en memoria", C_VERDE, C_FONDO);
        else uiTexto(6, 17, "✓ Guardado (poco parejo)", C_NARANJA, C_FONDO);
        const char *et[6] = {"Rango prom.", "Lím. seguro", "F máx prom.", "Vel. máx", "Flex / Ext", "Cable"};
        for (uint8_t i = 0; i < 6; i++) {
          int16_t x = (i % 2) ? 82 : 4, y = 27 + 26 * (i / 2);
          uiTile(x, y, 74, 24, et[i]);
          switch (i) {
            case 0: snprintf(b, sizeof(b), "%s°", fmtNum(n, perfil.angMaxProm - perfil.angIni, 1)); break;
            case 1: snprintf(b, sizeof(b), "%s°", fmtNum(n, perfil.angLim, 0)); break;
            case 2: snprintf(b, sizeof(b), "%s N", fmtNum(n, perfil.fMaxProm, 2)); break;
            case 3: snprintf(b, sizeof(b), "%s °/s", fmtNum(n, perfil.velMaxProm, 0)); break;
            case 4: snprintf(b, sizeof(b), "%s/%s s", fmtNum(n, perfil.tFlexProm, 1), fmtNum(m, perfil.tExtProm, 1)); break;
            default:
              strcpy(b, perfil.kValido ? "acorta flex" : "K sin medir");
              break;
          }
          uiTexto(x + 4, y + 13, b, (i == 5 && !perfil.kValido) ? C_NARANJA : C_BLANCO, C_FONDO);
        }
        uiPie1("A0:Ejercicio   A1:Más");
      } else {
        uiEncabezado("DETALLE POR REPETICIÓN", C_VERDE);
        uiTexto(6, 18, "Rep  Ángulo    Tensión", C_GRIS, C_FONDO);
        for (uint8_t i = 0; i < CAL_REPS; i++) {
          const RepCal &r = cm.reps[i];
          char a[8], c[8];
          snprintf(b, sizeof(b), "%u  %s-%s°", (unsigned)(i + 1), fmtNum(a, r.angMin, 0), fmtNum(c, r.angMax, 0));
          uiTexto(6, 30 + 11 * i, b, C_BLANCO, C_FONDO);
          snprintf(b, sizeof(b), "%s-%sN", fmtNum(a, r.fMin, 1), fmtNum(c, r.fMax, 1));
          uiTexto(96, 30 + 11 * i, b, C_BLANCO, C_FONDO);
        }
        snprintf(b, sizeof(b), "K %s c/° r² %s", fmtNum(n, perfil.kCable, 2), fmtNum(m, perfil.kR2, 2));
        uiTexto(6, 68, b, perfil.kValido ? C_BLANCO : C_NARANJA, C_FONDO);
        snprintf(b, sizeof(b), "Inicio %s°  Fmín %sN", fmtNum(n, perfil.angIni, 1), fmtNum(m, perfil.fMinProm, 2));
        uiTexto(6, 80, b, C_BLANCO, C_FONDO);
        snprintf(b, sizeof(b), "Objetivo hasta %s°", fmtNum(n, rangoCalibrado(), 0));
        uiTexto(6, 92, b, C_AMARILLO, C_FONDO);
        uiPie1("A0:Ejercicio   A1:Volver");
      }
      break;

    case V_SES_PREP:
      uiEncabezado(modoPrep == 3 ? "03 MOVIMIENTO" : "04 FUERZA", C_MAGENTA);
      for (uint8_t i = 0; i < 4; i++) dibujarOpcionPrep(i);
      uiPie1("A0:OK  A1:Mover  D4:STOP");
      break;

    case V_SESION: {
      uiEncabezado(ses.modo == 3 ? "03 MOVIMIENTO" : "04 FUERZA", C_MAGENTA);
      uiTile(4, 17, 74, 30, "Ángulo");
      uiTile(82, 17, 74, 30, "Fuerza");
      screen.drawRect(4, 50, 152, 12, C_MAGENTA);
      float esc = escalaBarraSes();
      int16_t xm = 6 + (int16_t)(148.0f * constrain(ses.objetivo / esc, 0.0f, 1.0f));
      xRetAnt = -1;
      marcasBarraSes();
      snprintf(b, sizeof(b), "%s°", fmtNum(n, ses.objetivo, 0));
      uiTexto(xm - 9 < 4 ? 4 : (xm + 9 > 156 ? 138 : xm - 9), 66, b, C_AMARILLO, C_FONDO);
      if (perfilValido) {
        int16_t xl = 6 + (int16_t)(148.0f * constrain(angAvisoRango() / esc, 0.0f, 1.0f));
        snprintf(b, sizeof(b), "máx %s°", fmtNum(n, angAvisoRango(), 0));
        int16_t xt = xl - 21 < 4 ? 4 : (xl + 21 > 156 ? 114 : xl - 21);
        if (abs(xt - xm) < 44) xt = xl > xm ? xm + 26 : xm - 70;
        if (xt < 4) xt = 4;
        if (xt > 114) xt = 114;
        uiTexto(xt, 66, b, C_ROJO, C_FONDO);
      }
      uiTile(4, 75, 74, 30, "Reps");
      screen.drawRect(82, 75, 74, 30, C_MAGENTA);
      screen.fillRect(4, 108, 152, 4, C_PANEL);
      uiPie1("A1(m):Terminar  D4:STOP");
      break;
    }

    case V_SES_FIN: {
      uiEncabezado(ses.modo == 3 ? "RESULTADO · 03" : "RESULTADO · 04", C_VERDE);
      float pct = sesPctExito();
      uint16_t cp = pct >= 70.0f ? C_VERDE : (pct >= 40.0f ? C_AMARILLO : C_NARANJA);
      snprintf(b, sizeof(b), "%u/%u", (unsigned)ses.exitosas, (unsigned)ses.hechas);
      screen.textoFondo(6, 19, b, cp, C_FONDO, 3, 0);
      snprintf(b, sizeof(b), "%s%%", fmtNum(n, pct, 0));
      uiTextoDer(154, 19, b, C_BLANCO, C_FONDO, 2, 0);
      uiTextoDer(154, 37, "éxito", C_GRIS, C_FONDO, 1, 0);
      if (ses.libFalla) uiTexto(6, 46, "Libere el cable a mano", C_ROJO, C_FONDO);
      else {
        screen.fillRect(4, 47, 152, 5, C_PANEL);
        screen.fillRect(4, 47, (int16_t)(152.0f * pct / 100.0f), 5, cp);
      }
      const char *et[3] = {"Ángulo", ses.modo == 4 ? "Fuerza" : "Fuerza máx.", "Tiempo"};
      for (uint8_t i = 0; i < 3; i++) {
        int16_t y = 60 + 15 * i;
        uiTexto(8, y, et[i], C_GRIS, C_FONDO);
        if (i == 0) snprintf(b, sizeof(b), "%s°", ses.hechas ? fmtNum(n, sesPromAngMax(), 0) : "--");
        else if (i == 1) {
          float f = ses.modo == 4 && ses.nFMed ? ses.sumFMed / ses.nFMed : sesPromFMax();
          snprintf(b, sizeof(b), "%s N", ses.hechas ? fmtNum(n, f, 1) : "--");
        } else {
          unsigned long s = (unsigned long)sesDuracionS();
          snprintf(b, sizeof(b), "%lu:%02lu", s / 60, s % 60);
        }
        uiTextoDer(152, y, b, C_BLANCO, C_FONDO, 1, 0);
      }
      if (ses.finPag == 1) {
        screen.fillRect(0, 56, 160, 59, C_FONDO);
        uiTexto(6, 60, "Has superado el rango", C_NARANJA, C_FONDO);
        uiTexto(6, 70, "establecido.", C_NARANJA, C_FONDO);
        uiTexto(6, 86, "¿Cómo te sentiste?", C_BLANCO, C_FONDO);
        uiPie1("A0: bien      A1: mal");
      } else if (ses.finPag == 2) {
        screen.fillRect(0, 56, 160, 59, C_FONDO);
        uiTexto(6, 57, "Intenta mantenerte dentro", C_BLANCO, C_FONDO);
        uiTexto(6, 66, "de tu rango para evitar", C_BLANCO, C_FONDO);
        uiTexto(6, 75, "lesiones. Tu rango es:", C_BLANCO, C_FONDO);
        snprintf(b, sizeof(b), "%s° - %s°", fmtNum(n, perfil.angIni, 0), fmtNum(m, perfil.angMaxMax, 0));
        uiTextoCentro(80, 90, b, C_AMARILLO, C_FONDO, 2);
        uiPie1("A0:Continuar");
      } else uiPie1("A0:Continuar");
      break;
    }

    case V_COMODO:
      uiEncabezado("PONTE CÓMODO", C_MAGENTA);
      uiTextoCentro(80, 30, "Ajusta el cable", C_BLANCO, C_FONDO, 1);
      uiTextoCentro(80, 42, "hasta sentirlo cómodo", C_BLANCO, C_FONDO, 1);
      screen.drawRect(4, 62, 152, 10, C_MAGENTA);
      screen.fillRect(79, 59, 2, 16, C_GRIS);
      uiPie2("A0 recoge   A1 suelta", "D4 listo");
      break;

    case V_CONFORT:
      uiEncabezado("¿ESTÁS CÓMODO?", C_MAGENTA);
      uiTextoCentro(80, 30, "Antes de empezar:", C_GRIS, C_FONDO, 1);
      uiTextoCentro(80, 46, "¿Sientes el cable", C_BLANCO, C_FONDO, 1);
      uiTextoCentro(80, 58, "firme pero cómodo?", C_BLANCO, C_FONDO, 1);
      uiPie2(confortCal ? "A0: sí, seguir" : "A0: sí, empezar", "A1: no, ajustar el cable");
      break;

    case V_STOP:
      if (modoUsuario) {
        bool emerg = !strcmp(causaParada, "Botón D4") || !strcmp(causaParada, "Botón PC") ||
                     !strcmp(causaParada, "D4 activo al encender");
        bool lim = !emerg && (claseFalla(causaParada) == CF_LIMITE || !strcmp(causaParada, "Tensión > 25 N"));
        uiEncabezado(emerg ? "PARADA DE EMERGENCIA" : lim ? "LÍMITES SUPERADOS" : "FALLA TÉCNICA", C_ROJO);
        uiMarco(4, 17, 152, 24, C_ROJO, 2);
        screen.fillTriangle(17, 20, 8, 37, 26, 37, C_AMARILLO);
        screen.textoFondo(15, 27, "!", C_FONDO, C_AMARILLO, 1, 0);
        const char *a1, *a2;
        if (emerg) { a1 = "Movimiento detenido"; a2 = sesRetenida ? "Progreso guardado" : ""; }
        else if (lim) { a1 = "Sesión terminada"; a2 = "por seguridad"; }
        else { a1 = textoUsuario(causaParada); a2 = "Avise al equipo"; }
        uiTexto(32, 20, a1, C_BLANCO, C_FONDO);
        uiTexto(32, 30, a2, C_GRIS, C_FONDO);
        screen.drawRect(4, 45, 152, 40, C_MAGENTA);
        break;
      }
      uiEncabezado("PARADA", C_ROJO);
      uiMarco(4, 17, 152, 22, C_ROJO, 2);
      uiTextoCentro(80, 24, causaParada, C_BLANCO, C_FONDO, 1);
      screen.drawRect(4, 45, 152, 40, C_MAGENTA);
      break;

    case V_MENSAJE:
      uiEncabezado("JIMMY AVISA", C_NARANJA);
      screen.fillTriangle(80, 20, 66, 44, 94, 44, C_NARANJA);
      screen.textoFondo(77, 33, "!", C_FONDO, C_NARANJA, 1, 0);
      uiTextoCentro(80, 54, aviso1, C_NARANJA, C_FONDO, 1);
      uiTextoCentro(80, 68, aviso2, C_BLANCO, C_FONDO, 1);
      uiPie1("A0:Volver        D4:STOP");
      break;

    case V_REINICIO:
      uiEncabezado("AVISO DE REINICIO", C_NARANJA);
      uiTexto(5, 24, "JIMMY se reinició durante", C_BLANCO, C_FONDO);
      uiTexto(5, 36, "una sesión. El motor está", C_BLANCO, C_FONDO);
      uiTexto(5, 48, "detenido. Revise que el", C_BLANCO, C_FONDO);
      uiTexto(5, 60, "cable no quede tenso y", C_BLANCO, C_FONDO);
      uiTexto(5, 72, "que el usuario esté bien.", C_BLANCO, C_FONDO);
      uiTexto(5, 90, "La sesión no se reanuda.", C_AMARILLO, C_FONDO);
      uiPie1("A0:Entendido     D4:STOP");
      break;
  }
}

// Partes que cambian en cada pantalla
const uint8_t ORDEN_SES[] = {7, 0, 2, 1, 3, 2, 4, 5, 2, 6};

uint8_t datosVista() {
  switch (vista) {
    case V_COMPONENTES:  return 3;
    case V_PRUEBA_MOTOR: return 5;
    case V_DIAG_AS: case V_DIAG_CELDA: case V_MANUAL: return 6;
    case V_RENDIMIENTO:  return 7;
    case V_CALENC:       return 5;
    case V_CALMOV_PREP:  return 2;
    case V_CALMOV:       return 6;
    case V_SES_PREP:     return 2;
    case V_SESION:       return sizeof(ORDEN_SES);
    case V_STOP:         return 5;
    case V_COMODO:       return 3;
    default:             return 0;
  }
}

void lineaEstadoAS(uint8_t i) {
  if (!AS5600_INSTALADO) { uiLinea(i, "AS5600: no instalado", C_GRIS); return; }
  switch (asEstado) {
    case AS_CON_IMAN: uiLinea(i, "AS5600: con imán", C_VERDE); break;
    case AS_SIN_IMAN: uiLinea(i, "AS5600: SIN IMÁN", C_ROJO); break;
    default:          uiLinea(i, "AS5600: NO RESPONDE", C_ROJO); break;
  }
}

void lineaFuerza(uint8_t i, const char *prefijo) {
  char b[30], n[16];
  if (fuerzaValida()) {
    snprintf(b, sizeof(b), "%s%s N", prefijo, fmtNum(n, fFilt, 2));
    uiLinea(i, b, fabs(fN) >= F_LIMITE_BANCO_N ? C_ROJO : C_BLANCO);
  } else {
    snprintf(b, sizeof(b), "%s-- (%s)", prefijo, textoFallaCelda());
    uiLinea(i, b, C_GRIS);
  }
}

void datoPruebaMotor(uint8_t i) {
  char b[30], n[12];
  switch (i) {
    case 0: screen.textoFondo(6, 50, pm.msg, pm.colorMsg, C_FONDO, 1, 25); break;
    case 1:
      if (pm.estado >= PM_PAUSA) snprintf(b, sizeof(b), "Soltar:  %ld c  %s c/s", pm.dSoltar, fmtNum(n, pm.vSoltar, 0));
      else strcpy(b, "Soltar:  --");
      screen.textoFondo(6, 61, b, C_BLANCO, C_FONDO, 1, 25);
      break;
    case 2:
      if (pm.estado == PM_FIN && pm.dRecoger != 0) snprintf(b, sizeof(b), "Recoger: %ld c  %s c/s", pm.dRecoger, fmtNum(n, pm.vRecoger, 0));
      else strcpy(b, "Recoger: --");
      screen.textoFondo(6, 72, b, C_BLANCO, C_FONDO, 1, 25);
      break;
    case 3:
      if (fuerzaValida()) snprintf(b, sizeof(b), "Tensión: %s N", fmtNum(n, fFilt, 2));
      else snprintf(b, sizeof(b), "Tensión: -- (%s)", textoFallaCelda());
      screen.textoFondo(6, 83, b, fuerzaValida() ? C_BLANCO : C_ROJO, C_FONDO, 1, 25);
      break;
    default:
      if (resPrueba == RP_OK) {
        snprintf(b, sizeof(b), "Signo enc. %+d (conf. %+d)", (int)encSigno, (int)ENC_SIGNO_RECOGER);
        screen.textoFondo(6, 94, b, encSigno == ENC_SIGNO_RECOGER ? C_GRIS : C_NARANJA, C_FONDO, 1, 25);
      } else screen.textoFondo(6, 94, "Conexión física: por enc.", C_GRIS, C_FONDO, 1, 25);
      break;
  }
}

void datoDiagAS(uint8_t i) {
  char b[30], n[16];
  if (i == 0) lineaEstadoAS(0);
  else if (i == 1) {
    if (anguloOk()) { snprintf(b, sizeof(b), "Calibrado: %s°", fmtNum(n, angFilt, 1)); uiLinea(1, b, C_AMARILLO); }
    else uiLinea(1, angCalValida ? "Calibrado: --" : "Calibrado: sin calibrar", C_GRIS);
  } else if (i == 2) {
    if (asEstado != AS_NO_DETECTADO) snprintf(b, sizeof(b), "Crudo: %u (%s°)", (unsigned)asRaw, fmtNum(n, asRawDeg(), 1));
    else strcpy(b, "Crudo: --");
    uiLinea(2, b, C_BLANCO);
  } else if (i == 3) {
    if (asEstado == AS_CON_IMAN) snprintf(b, sizeof(b), "Rel. cero: %s°", fmtNum(n, asDeg() - asCeroDeg, 1));
    else strcpy(b, "Rel. cero: --");
    uiLinea(3, b, C_BLANCO);
  } else if (i == 4) {
    if (asEstado != AS_NO_DETECTADO) snprintf(b, sizeof(b), "AGC %u  Mag %u  %sHz", (unsigned)asAgc, (unsigned)asMag, fmtNum(n, est.hzAS, 0));
    else strcpy(b, "AGC --  Mag --");
    uiLinea(4, b, C_BLANCO);
  } else {
    if (asEstado == AS_NO_DETECTADO)  uiLinea(5, "Revise SDA SCL VCC GND", C_ROJO);
    else if (asEstado == AS_SIN_IMAN) uiLinea(5, "Acerque el imán", C_ROJO);
    else if (asStatus & 0x10)         uiLinea(5, "Campo DÉBIL: acercar", C_NARANJA);
    else if (asStatus & 0x08)         uiLinea(5, "Campo FUERTE: alejar", C_NARANJA);
    else                              uiLinea(5, "Campo en rango", C_VERDE);
  }
}

void datoDiagCelda(uint8_t i) {
  char b[30], n[16];
  if (i == 0) {
    if (!celdaCalibrada) uiLinea(0, "Tensión: sin calibrar", C_NARANJA);
    else lineaFuerza(0, "Tensión: ");
  } else if (i == 1) {
    if (fuerzaValida()) snprintf(b, sizeof(b), "Masa eq.: %s g", fmtNum(n, fFilt * 1000.0f / G_STD, 1));
    else strcpy(b, "Masa eq.: --");
    uiLinea(1, b, C_BLANCO);
  } else if (i == 2) {
    snprintf(b, sizeof(b), "Bruto: %ld c", (long)hxRaw);
    uiLinea(2, b, C_BLANCO);
  } else if (i == 3) {
    snprintf(b, sizeof(b), "Tasa: %s Hz", fmtNum(n, hxTasaHz, 1));
    uiLinea(3, b, C_BLANCO);
  } else if (i == 4) {
    int32_t pp = hxVentanaPicoPico();
    if (pp < 0) strcpy(b, "Ruido: --");
    else if (celdaCalibrada) snprintf(b, sizeof(b), "Ruido: %s N p-p", fmtNum(n, pp / fabs(hxCuentasPorN), 3));
    else snprintf(b, sizeof(b), "Ruido: %ld c p-p", (long)pp);
    uiLinea(4, b, C_BLANCO);
  } else {
    if (taraEnCurso) uiLinea(5, "Tarando: no tocar", C_AMARILLO);
    else if (estadoHX() != HX_OK) uiLinea(5, textoFallaCelda(), C_ROJO);
    else if (!celdaCalibrada) uiLinea(5, "Calibre la celda (2.1)", C_NARANJA);
    else uiLinea(5, "Lectura OK", C_VERDE);
  }
}

void datoManual(uint8_t i) {
  static const char *const NOMBRES[] = {
    "DETENIDO", "RECOGIENDO", "SOLTANDO", "LÍMITE TENSIÓN", "SIN CELDA", "SIN AVANCE", "TIEMPO MÁX"
  };
  char b[30];
  if (i == 0) {
    snprintf(b, sizeof(b), "Estado: %s", NOMBRES[manEstado]);
    uiLinea(0, b, manEstado <= MAN_SOLTANDO ? C_AMARILLO : C_ROJO);
  } else if (i == 1) {
    uiLinea(1, manDir > 0 ? "Sentido: RECOGER" : "Sentido: SOLTAR", C_BLANCO);
  } else if (i == 2) {
    snprintf(b, sizeof(b), "PWM: %d / %u %%", (int)fabs(pwmAct), (unsigned)NIVELES_PWM_MANUAL[nivelPwmManual]);
    uiLinea(2, b, C_BLANCO);
  } else if (i == 3) lineaFuerza(3, "F: ");
  else if (i == 4) {
    snprintf(b, sizeof(b), "Encoder: %ld c", leerCuentasMotor());
    uiLinea(4, b, C_BLANCO);
  } else {
    switch (manEstado) {
      case MAN_LIMITE:     uiLinea(5, "Límite F: solo soltar", C_NARANJA); break;
      case MAN_SIN_CELDA:  uiLinea(5, "Sin celda: no recoge", C_NARANJA); break;
      case MAN_SIN_AVANCE: uiLinea(5, "Sin avance: suelte A0", C_ROJO); break;
      case MAN_TIEMPO:     uiLinea(5, "Máx 8 s: suelte A0", C_NARANJA); break;
      default:             uiLinea(5, "Límite banco: 10 N", C_GRIS); break;
    }
  }
}

void datoRendimiento(uint8_t i) {
  char b[30], n[12], m[12];
  switch (i) {
    case 0: snprintf(b, sizeof(b), "Ciclo %s Hz, máx %s ms", fmtNum(n, est.hzLoop, 0), fmtNum(m, est.loopMaxUs / 1000.0f, 1)); break;
    case 1: snprintf(b, sizeof(b), "AS5600 %s Hz (obj. 50)", fmtNum(n, est.hzAS, 1)); break;
    case 2: snprintf(b, sizeof(b), "Celda %s Hz (obj. 10)", fmtNum(n, est.hzHX, 1)); break;
    case 3: snprintf(b, sizeof(b), "Lazo vel. %s Hz", fmtNum(n, est.hzVel, 0)); break;
    case 4: snprintf(b, sizeof(b), "PI tensión %s Hz", fmtNum(n, est.hzCtrlF, 1)); break;
    case 5: snprintf(b, sizeof(b), "D4 revisión máx %lu us", (unsigned long)est.gapD4Max); break;
    default:
      if (est.reposoMs > 0) snprintf(b, sizeof(b), "Parada: reposo %ld ms", est.reposoMs);
      else strcpy(b, "Parada: sin medición");
      break;
  }
  uiLinea(i, b, i == 6 ? C_AMARILLO : C_BLANCO);
}

void datoCalEnc(uint8_t i) {
  char b[30], n[12];
  switch (i) {
    case 0: {
      if (!cambio(0, ce.estado)) break;
      const char *paso, *l1, *l2;
      switch (ce.estado) {
        case CE_CERO: case CE_PROMEDIANDO:
          paso = "Paso 1 de 3"; l1 = "Estire el dedo en su"; l2 = "posición cómoda, quieto."; break;
        case CE_FLEXION:
          paso = "Paso 2 de 3"; l1 = "Doble despacio el"; l2 = "dedo (más de 20°)."; break;
        case CE_RETORNO:
          paso = "Paso 3 de 3"; l1 = "Estire el dedo hasta"; l2 = "la posición inicial."; break;
        default:
          paso = "Completo ✓"; l1 = "Ángulo calibrado en"; l2 = "tiempo real:"; break;
      }
      screen.textoFondo(6, 18, paso, ce.estado == CE_LISTO ? C_VERDE : C_AMARILLO, C_FONDO, 1, 12);
      screen.textoFondo(8, 31, l1, C_BLANCO, C_FONDO, 1, 24);
      screen.textoFondo(8, 42, l2, C_BLANCO, C_FONDO, 1, 24);
      if (ce.estado == CE_CERO) uiPie2("A0:Registrar 0°", "A1(m):Menú  D4:STOP");
      else if (ce.estado == CE_LISTO) uiPie2("A0:Terminar A1:Repetir", "A1(m):Menú  D4:STOP");
      else uiPie2("A1:Reiniciar pasos", "A1(m):Menú  D4:STOP");
      break;
    }
    case 1: {
      float v;
      if (ce.estado == CE_LISTO) v = anguloOk() ? angFilt : NAN;
      else if (ce.estado == CE_FLEXION || ce.estado == CE_RETORNO) v = asEstado == AS_CON_IMAN ? calEncDelta() : NAN;
      else v = asEstado == AS_CON_IMAN ? asRawDeg() : NAN;
      snprintf(b, sizeof(b), "%s°", fmtNum(n, v, 1));
      screen.textoFondo(8, 68, b, C_BLANCO, C_FONDO, 2, 6);
      break;
    }
    case 2: {
      const char *t; uint16_t c;
      if (asEstado == AS_NO_DETECTADO) { t = "sin conexión"; c = C_ROJO; }
      else if (asEstado == AS_SIN_IMAN) { t = "sin imán"; c = C_ROJO; }
      else if (asStatus & 0x10) { t = "débil"; c = C_NARANJA; }
      else if (asStatus & 0x08) { t = "fuerte"; c = C_NARANJA; }
      else { t = "adecuado ✓"; c = C_VERDE; }
      screen.textoFondo(92, 70, t, c, C_FONDO, 1, 10);
      break;
    }
    case 3: {
      float a = NAN;
      if (ce.estado == CE_LISTO && anguloOk()) a = angFilt;
      else if (ce.estado == CE_FLEXION || ce.estado == CE_RETORNO) a = fabs(ce.delta);
      float frac = isfinite(a) ? (a - ANG_MIN_SEGURO) / (ANG_LIMITE_ABS - ANG_MIN_SEGURO) : 0.0f;
      uiBarraDin(5, 86, 150, 7, frac, C_MAGENTA, C_FONDO, bcA);
      break;
    }
    case 4: screen.textoFondo(6, 96, ce.msg, ce.colorMsg, C_FONDO, 1, 25); break;
    default: break;
  }
}

void datoCalMovPrep(uint8_t i) {
  char b[32], n[12], m[12];
  (void)m;
  if (i == 0) {
    snprintf(b, sizeof(b), "%s°", anguloOk() ? fmtNum(n, angFilt, 0) : "--");
    screen.textoFondo(8, 40, b, C_BLANCO, C_FONDO, 2, 5);
    fmtFuerzaTile(b, fuerzaValida() ? fFilt : NAN);
    screen.textoFondo(86, 40, b, C_BLANCO, C_FONDO, 2, 5);
  } else {
    const char *mot = motivoNoCalMov();
    screen.textoFondo(6, 17, mot ? mot : "Dedo estirado y relajado", mot ? C_NARANJA : C_GRIS, C_FONDO, 1, 25);
  }
}

void datoCalBarra() {
  float maxReg = 0.0f;
  for (uint8_t i = 0; i < cm.nValidas; i++) maxReg = fmaxf(maxReg, cm.reps[i].angMax);
  bool enRep = cm.estado == CM_CAPTURA && !cm.esperaReposo && detCal.fase != FR_REPOSO;
  float maxRep = enRep ? detCal.angMax : 0.0f;
  float esc = fmaxf(60.0f, ceilf((fmaxf(maxReg, maxRep) + 20.0f) / 10.0f) * 10.0f);
  esc = fminf(esc, ANG_MAX_CRITICO);
  if ((int32_t)esc != escCalAnt) {
    escCalAnt = (int32_t)esc;
    bcCal.w = -1;
    screen.fillRect(4, 77, 152, 4, C_FONDO);
    screen.fillRect(4, 96, 152, 4, C_FONDO);
    marcasCalAnt[0] = marcasCalAnt[1] = marcasCalAnt[2] = -1;
  }
  float a = anguloOk() ? constrain(angFilt, 0.0f, esc) : 0.0f;
  uint16_t c = enRep && detCal.fase == FR_EXTENSION ? C_VERDE : C_MAGENTA;
  uiBarraDin(6, 84, 148, 8, a / esc, c, C_PANEL, bcCal);
  int32_t xs[3] = {
    maxReg > 0.0f ? 6 + (int32_t)(148.0f * constrain(maxReg / esc, 0.0f, 1.0f)) : -1,
    enRep ? 6 + (int32_t)(148.0f * constrain(maxRep / esc, 0.0f, 1.0f)) : -1,
    enRep ? 6 + (int32_t)(148.0f * constrain(detBajo(detCal) / esc, 0.0f, 1.0f)) : -1 };
  const int16_t ys[3] = {77, 77, 96};
  const uint16_t cs[3] = {C_GRIS, C_BLANCO, C_VERDE};
  for (uint8_t k = 0; k < 3; k++) {
    if (xs[k] == marcasCalAnt[k]) continue;
    if (marcasCalAnt[k] >= 0) screen.fillRect(marcasCalAnt[k] - 1, ys[k], 3, 4, C_FONDO);
    marcasCalAnt[k] = xs[k];
  }
  for (uint8_t k = 0; k < 3; k++) if (xs[k] >= 0) screen.fillRect(xs[k] - 1, ys[k], 3, 4, cs[k]);
}

void datoCalMov(uint8_t i) {
  char b[16], n[12];
  switch (i) {
    case 0: screen.textoFondo(6, 18, cm.msg, cm.colorMsg, C_FONDO, 1, 25); break;
    case 1:
      if (!cambio(1, cm.nValidas)) break;
      for (uint8_t k = 0; k < CAL_REPS; k++) {
        int16_t x = 100 + 18 * k;
        screen.fillCircle(x, 34, 5, k < cm.nValidas ? C_VERDE : C_FONDO);
        screen.drawCircle(x, 34, 5, k < cm.nValidas ? C_VERDE : C_MAGENTA);
      }
      break;
    case 2:
      snprintf(b, sizeof(b), "%s°", anguloOk() ? fmtNum(n, angFilt, 0) : "--");
      screen.textoFondo(8, 56, b, C_BLANCO, C_FONDO, 2, 5);
      break;
    case 3:
      fmtFuerzaTile(b, fuerzaValida() ? fFilt : NAN);
      screen.textoFondo(86, 56, b, C_BLANCO, C_FONDO, 2, 5);
      break;
    case 4: {
      int32_t w = pz.on ? (int32_t)(152.0f * constrain((millis() - pz.t0) / (float)T_PAUSA_BARRA_MS, 0.0f, 1.0f)) : -1;
      if (!cambio(4, w)) break;
      if (w < 0) { screen.fillRect(4, 103, 152, 4, C_FONDO); break; }
      screen.fillRect(4, 103, w, 4, C_NARANJA);
      screen.fillRect(4 + w, 103, 152 - w, 4, C_PANEL);
      break;
    }
    case 5: datoCalBarra(); break;
  }
}

void datoSesPrep(uint8_t i) {
  char b[32], n[12], m[12];
  if (i == 0) {
    const char *mot = motivoNoSesion(modoPrep);
    screen.textoFondo(6, 27, mot ? mot : "", C_NARANJA, C_FONDO, 1, 25);
  } else {
    snprintf(b, sizeof(b), "Ángulo %s°", anguloOk() ? fmtNum(m, angFilt, 0) : "--");
    screen.textoFondo(6, 17, b, C_BLANCO, C_FONDO, 1, 11);
    snprintf(b, sizeof(b), "Fuerza %s N", fuerzaValida() ? fmtNum(n, fFilt, 2) : "--");
    uiTextoDer(154, 17, b, C_BLANCO, C_FONDO, 1, 13);
  }
}

void datoSesion(uint8_t k) {
  char b[24], n[12];
  switch (ORDEN_SES[k]) {
    case 7: {
      if (pz.on) {
        int32_t w = (int32_t)(160.0f * constrain((millis() - pz.t0) / (float)T_PAUSA_BARRA_MS, 0.0f, 1.0f));
        if (pz.ultBarra < 0) {
          screen.fillRect(0, 0, 160, 15, C_PANEL);
          screen.fillRect(0, 0, 3, 11, C_NARANJA);
          screen.textoFondo(7, 2, textoUsuario(pz.causa), C_NARANJA, C_PANEL, 1, 25);
          pz.ultBarra = 0;
          cambio(7, -2);
        }
        if (cambio(7, w)) {
          screen.fillRect(0, 11, w, 4, C_NARANJA);
          screen.fillRect(w, 11, 160 - w, 4, C_FONDO);
        }
      } else if (cambio(7, -1)) {
        screen.fillRect(0, 0, 160, 15, C_FONDO);
        screen.fillRect(0, 0, 160, 14, C_PANEL);
        screen.fillRect(0, 0, 3, 14, C_MAGENTA);
        screen.textoFondo(7, 3, ses.modo == 3 ? "03 MOVIMIENTO" : "04 FUERZA", C_BLANCO, C_PANEL, 1, 0);
        screen.drawFastHLine(0, 14, 160, C_MAGENTA);
      }
      break;
    }
    case 0: {
      int32_t v = anguloOk() ? (int32_t)lroundf(angFilt) : 9999;
      if (!cambio(0, v)) break;
      if (v == 9999) strcpy(b, "--");
      else snprintf(b, sizeof(b), "%ld°", (long)v);
      screen.textoFondo(8, 29, b, C_BLANCO, C_FONDO, 2, 5);
      break;
    }
    case 1: {
      if (!cambio(1, ses.hechas * 256 + ses.exitosas)) break;
      snprintf(b, sizeof(b), "%u/%u", (unsigned)ses.hechas, (unsigned)ses.total);
      screen.textoFondo(8, 87, b, C_BLANCO, C_FONDO, 2, 5);
      snprintf(b, sizeof(b), "✓%u", (unsigned)ses.exitosas);
      uiTextoDer(74, 78, b, C_VERDE, C_FONDO, 1, 4);
      break;
    }
    case 2: {
      float esc = escalaBarraSes();
      float a = anguloOk() ? angFilt : 0.0f;
      uint16_t c = a > angAvisoRango() ? C_ROJO : a >= ses.objetivo - TOL_EXITO_DEG ? C_VERDE : C_MAGENTA;
      uiBarraDin(6, 52, 148, 8, a / esc, c, C_PANEL, bcA);
      int32_t xb = (ses.sub == SS_ACTIVA && det.fase != FR_REPOSO) ? 6 + (int32_t)(148.0f * constrain(detBajo(det) / esc, 0.0f, 1.0f)) : -1;
      if (cambio(6, xb)) {
        if (xRetAnt >= 0) screen.fillRect(xRetAnt - 1, 61, 3, 5, C_FONDO);
        if (xb >= 0) screen.fillRect(xb - 1, 61, 3, 5, C_VERDE);
        xRetAnt = xb;
        marcasBarraSes();
      }
      break;
    }
    case 3: {
      int32_t v = fuerzaValida() ? (int32_t)lroundf(fFilt * 100.0f) : 99999;
      int32_t r = ses.modo == 4 ? (int32_t)lroundf(lf.fRef * 10.0f) : 0;
      if (cambio(2, v)) {
        fmtFuerzaTile(b, v == 99999 ? NAN : fFilt);
        screen.textoFondo(86, 29, b, fFilt > 0.8f * F_LIMITE_OPER_N ? C_ROJO : C_BLANCO, C_FONDO, 2, 5);
      }
      (void)r;
      break;
    }
    case 4: {
      uint8_t ind = indicacion(det, ses.objetivo);
      int8_t seg = (ses.sub == SS_ACTIVA && rz.mant) ? (int8_t)ceilf(fmaxf(0.0f, rz.tMant - rz.tMantAcum)) : -1;
      bool motivo = ses.motivoRep && millis() - ses.tMotivo < T_MOTIVO_MS && !pz.on;
      int32_t f = pz.on ? (millis() - pz.t0 > T_PAUSA_BARRA_MS ? 401 : 400) : motivo ? 500 + ses.motivoRep :
                  ses.esperaReposo ? 700 :
                  seg >= 0 ? 300 + seg : ses.sub == SS_ACTIVA ? 100 + ind : 10 + ses.sub;
      if (!cambio(4, f)) break;
      const char *t; uint16_t c;
      char bm[12];
      if (ses.sub == SS_PRETENSION) { t = "Tensando"; c = C_AMARILLO; }
      else if (ses.sub != SS_ACTIVA) { t = "Soltando"; c = C_AMARILLO; }
      else if (seg >= 0) { snprintf(bm, sizeof(bm), "Mantenga %ds", seg < 1 ? 1 : seg); t = bm; c = C_NARANJA; }
      else if (pz.on) { t = millis() - pz.t0 > T_PAUSA_BARRA_MS ? "Recuperando" : "En pausa"; c = C_NARANJA; }
      else if (motivo) { t = MR_L1[ses.motivoRep]; c = C_ROJO; }
      else if (ses.esperaReposo) { t = "Estire dedo"; c = C_MAGENTA; }
      else { t = IND_CORTO[ind]; c = indColor(ind); }
      screen.textoFondo(86, 82, t, c, C_FONDO, 1, 11);
      break;
    }
    case 5: {
      uint16_t c = C_GRIS;
      int32_t id;
      if (pz.on && millis() - pz.t0 > T_PAUSA_AYUDA_MS) {
        if (cambio(5, 50)) screen.textoFondo(86, 93, "Pida ayuda", C_NARANJA, C_FONDO, 1, 11);
        break;
      }
      if (ses.motivoRep && millis() - ses.tMotivo < T_MOTIVO_MS) {
        if (cambio(5, 600 + ses.motivoRep)) screen.textoFondo(86, 93, MR_L2[ses.motivoRep], C_ROJO, C_FONDO, 1, 11);
        break;
      }
      if (ses.ultimo == 1 && millis() - ses.tUltimo < 2000) {
        if (!cambio(5, 101)) break;
        snprintf(b, sizeof(b), "✓ Rep %s°", fmtNum(n, ses.ultimoAng, 0));
        screen.textoFondo(86, 93, b, C_VERDE, C_FONDO, 1, 11);
        break;
      }
      if (ses.objOk && det.fase != FR_REPOSO) {
        if (cambio(5, 102)) screen.textoFondo(86, 93, "Objetivo ✓", C_VERDE, C_FONDO, 1, 11);
        break;
      }
      (void)c;
      id = ses.modo == 4 ? (int32_t)lroundf(ses.fRes * 10.0f) : 0;
      if (!cambio(5, id)) break;
      if (ses.modo == 4) snprintf(b, sizeof(b), "Meta %s N", fmtNum(n, ses.fRes, 1));
      else b[0] = 0;
      screen.textoFondo(86, 93, b, C_AMARILLO, C_FONDO, 1, 11);
      break;
    }
    default:
      uiBarraDin(4, 108, 152, 4, ses.total ? (float)ses.hechas / ses.total : 0.0f, C_MAGENTA, C_PANEL, bcB);
      break;
  }
}

void datoParada(uint8_t i) {
  char b[30], n[12];
  switch (i) {
    case 0: {
      const char *t; uint16_t c;
      switch (faseParada) {
        case P_ESPERA_D4: t = botonStopFisico() ? "Motor sin energía" : "Preparando liberación"; c = C_AMARILLO; break;
        case P_LIBERANDO: t = "Soltando cable..."; c = C_AMARILLO; break;
        case P_LIBERADO:
          if (soltandoEnParada) { t = "Soltando al estirar..."; c = C_AMARILLO; }
          else { t = msgRecoger[0] ? msgRecoger : "Cable suelto ✓"; c = C_VERDE; }
          break;
        case P_RECOGIENDO: t = "Recogiendo cable..."; c = C_AMARILLO; break;
        default:          t = "Liberación MANUAL"; c = C_ROJO; break;
      }
      screen.textoFondo(9, 50, t, c, C_FONDO, 1, 23);
      break;
    }
    case 1: {
      float p = faseParada == P_LIBERADO ? 1.0f : (faseParada == P_LIBERANDO ? libProgreso() : 0.0f);
      if (faseParada == P_RECOGIENDO) p = fuerzaValida() ? fFilt / F_PRE_N : 0.0f;
      uiBarraDin(9, 62, 142, 6, p, faseParada == P_LIBERADO ? C_VERDE : C_AMARILLO, C_PANEL, bcA);
      break;
    }
    case 2:
      snprintf(b, sizeof(b), "%s N", fuerzaValida() ? fmtNum(n, fFilt, 2) : "--");
      screen.textoFondo(9, 72, b, C_BLANCO, C_FONDO, 1, 10);
      break;
    case 3: {
      const char *l1, *l2 = "";
      uint16_t c1 = C_AMARILLO;
      if (faseParada == P_ESPERA_D4) l1 = botonStopFisico() ? "Suelte D4 para seguir." : "Espere, no mueva el dedo";
      else if (faseParada == P_LIBERANDO) l1 = "Espere, no mueva el dedo";
      else if (faseParada == P_LIBERADO && sesRetenida) {
        l1 = "A0: continuar la sesión"; c1 = C_BLANCO;
        l2 = msgRecoger[0] ? msgRecoger : "";
      }
      else if (faseParada == P_LIBERADO) {
        l1 = "Mantenga A0 para salir"; c1 = C_BLANCO;
        if (!strncmp(causaParada, "Ángulo", 7)) {
          bool bajo = !strcmp(causaParada, "Ángulo bajo el mínimo");
          float lim = modoUsuario ? (bajo ? ANG_MIN_CRITICO : ANG_MAX_CRITICO) : (bajo ? ANG_MIN_SEGURO : ANG_MAX_SEGURO);
          snprintf(b, sizeof(b), "Límite: %s°", fmtNum(n, lim, 0));
          l2 = b;
        }
      }
      else if (faseParada == P_RECOGIENDO) l1 = "Suelte D4 para parar";
      else { l1 = motivoManual; c1 = C_ROJO; l2 = "Suelte el cable a mano."; }
      screen.textoFondo(6, 88, l1, c1, C_FONDO, 1, 25);
      screen.textoFondo(6, 97, l2, C_AMARILLO, C_FONDO, 1, 25);
      break;
    }
    default:
      if (!cambio(0, faseParada + (sesRetenida ? 10 : 0) + (modoUsuario ? 20 : 0))) break;
      if (sesRetenida && faseParada == P_LIBERADO) uiPie2("A0: continuar", "A1 mantenido: terminar");
      else if (sesRetenida && faseParada == P_MANUAL) uiPie2("A0 seguir  A1 reintentar", "A1 mantenido: terminar");
      else if (modoUsuario && faseParada == P_LIBERADO) uiPie1("A0 mantenido: salir");
      else if (faseParada == P_LIBERADO) uiPie2("A0 mantenido: salir", "D4 mantenido: recoger");
      else if (faseParada == P_RECOGIENDO) uiPie1("Suelte D4 para parar");
      else if (faseParada == P_MANUAL) uiPie2("A0 mantenido: salir", "A1: reintentar soltar");
      else uiPie1("Espere: soltando cable");
      break;
  }
}

void datoComodo(uint8_t i) {
  char b[24], n[12];
  switch (i) {
    case 0: break;
    case 1: {
      int32_t w = (int32_t)lroundf(73.0f * constrain(comodoDesp() / (float)comodoLim(), -1.0f, 1.0f));
      if (!cambio(1, w)) break;
      screen.fillRect(6, 64, 148, 6, C_PANEL);
      if (w > 0) screen.fillRect(80, 64, w, 6, C_VERDE);
      else if (w < 0) screen.fillRect(80 + w, 64, -w, 6, C_AMARILLO);
      screen.fillRect(79, 64, 2, 6, C_GRIS);
      break;
    }
    default: {
      bool mov = comCont || comPaso;
      const char *t = comMsg[0] ? comMsg : mov && comDir > 0 ? "Recogiendo..." :
                      mov && comDir < 0 ? "Soltando..." : "";
      int16_t x = 80 - 3 * (int16_t)contarGlifos(t);
      int32_t h = 7; for (const char *q = t; *q; q++) h = h * 31 + (uint8_t)*q;
      if (cambio(2, h)) { screen.fillRect(4, 84, 152, 10, C_FONDO); uiTexto(x < 4 ? 4 : x, 85, t, comMsg[0] ? C_NARANJA : C_AMARILLO, C_FONDO); }
      break;
    }
  }
}

void dibujarDato(uint8_t i) {
  switch (vista) {
    case V_COMPONENTES:  datoComponentes(i); break;
    case V_PRUEBA_MOTOR: datoPruebaMotor(i); break;
    case V_DIAG_AS:      datoDiagAS(i); break;
    case V_DIAG_CELDA:   datoDiagCelda(i); break;
    case V_MANUAL:       datoManual(i); break;
    case V_RENDIMIENTO:  datoRendimiento(i); break;
    case V_CALENC:       datoCalEnc(i); break;
    case V_CALMOV_PREP:  datoCalMovPrep(i); break;
    case V_CALMOV:       datoCalMov(i); break;
    case V_SES_PREP:     datoSesPrep(i); break;
    case V_SESION:       datoSesion(i); break;
    case V_STOP:         datoParada(i); break;
    case V_COMODO:       datoComodo(i); break;
    default: break;
  }
}

void actualizarPantalla() {
  if (redibujar) {
    redibujar = false;
    reiniciarCaches();
    dibujarVista();
    datoIdx = 0;
    ultimoDato = millis();
    return;
  }
  uint8_t n = datosVista();
  if (!n || millis() - ultimoDato < TFT_DATO_MS) return;
  ultimoDato = millis();
  if (datoIdx >= n) datoIdx = 0;
  dibujarDato(datoIdx++);
}

// Navegación
void cambiar(Vista v) {
  if (REAFIRMAR_AL_CAMBIAR) reafirmarPendiente = true;
  recogiendoConD4 = false;
  motorDetener();
  velReset();
  lib.activo = false;
  liberandoDesdeParada = false;
  vista = v;
  vistaDesde = millis();
  redibujar = true;
  evA0 = evA1 = BTN_NADA;
  ignorarBotones = true;
  tGuarda = millis();
}

void avisar(const char *a, const char *b, Vista volver) {
  copiarMsg(aviso1, a);
  copiarMsg(aviso2, b);
  vistaRetorno = volver;
  cambiar(V_MENSAJE);
}

uint8_t primeraCalPendiente() {
  if (!celdaCalibrada) return 0;
  if (!angCalValida) return 1;
  return 2;
}

uint8_t moverCursor(uint8_t &cur, uint8_t n) {
  uint8_t ant = cur;
  cur = (cur + 1) % n;
  return ant;
}

bool puedeGirarPantalla() {
  switch (vista) {
    case V_STOP: case V_MANUAL: case V_CALMOV: case V_SESION: case V_INICIO:
    case V_COMODO: case V_CONFORT: return false;
    case V_PRUEBA_MOTOR: return pm.estado == PM_LISTO || pm.estado == PM_FIN;
    default: return true;
  }
}

void entrarUsuario(Vista siFalta) {
  const char *falta = nullptr;
  if (!HX711_INSTALADO || !celdaCalibrada) falta = "Falta calibrar la celda";
  else if (!AS5600_INSTALADO || !angCalValida) falta = "Falta calibrar el ángulo";
  if (falta) { avisar(falta, siFalta == V_INICIO ? "Avise al administrador" : "Calibre antes", siFalta); return; }
  modoUsuario = true;
  movUsuarioOk = false;
  angRefHecha = false;
  angRefOff = 0.0f;
  curUsr = 0;
  curCmPrep = 0;
  Serial.println(F("# Modo usuario"));
  comodoEntrar(V_CALMOV_PREP);
}

void entrarAdmin(bool desdePc) {
  modoUsuario = false;
  curMenu = 0;
  Serial.println(desdePc ? F("# Modo administrador (PC)") : F("# Modo administrador"));
  cambiar(V_MENU);
}

bool enMenuAdmin() {
  return !modoUsuario && (vista == V_MENU || vista == V_COMPONENTES || vista == V_CAL_MENU);
}

// Qué hace cada botón en cada pantalla
void procesar() {
  bool ambos = presionado(btnA0) && presionado(btnA1);
  if (ambos && (vista == V_INICIO || modoUsuario || enMenuAdmin()) && puedeExportar()) {
    comboActivo = true;
    evA0 = evA1 = BTN_NADA;
    if (!tAmbos) tAmbos = millis();
    int16_t y = vista == V_INICIO ? 100 : 14, w = (int16_t)(120UL * (millis() - tAmbos) / T_ADMIN_MS);
    if (w > 120) w = 120;
    if (w != barraAdmin) { screen.fillRect(20, y, w, 3, C_AMARILLO); barraAdmin = w; }
    if (millis() - tAmbos >= T_ADMIN_MS) {
      tAmbos = 0; barraAdmin = -1;
      if (enMenuAdmin()) entrarUsuario(V_MENU);
      else entrarAdmin(false);
    }
    return;
  }
  if (tAmbos) { tAmbos = 0; barraAdmin = -1; redibujar = true; }
  if (comboActivo) {
    if (!presionado(btnA0) && !presionado(btnA1)) comboActivo = false;
    evA0 = evA1 = BTN_NADA;
    return;
  }

  if (evA1 == BTN_LARGO) {
    switch (vista) {
      case V_STOP: case V_SESION: case V_CALMOV: case V_MENU: case V_INICIO: case V_COMODO: break;
      case V_USUARIO: modoUsuario = false; cambiar(V_INICIO); return;
      default: cambiar(menuBase()); return;
    }
  }

  if (evA0 == BTN_LARGO && puedeGirarPantalla()) {
    girarPantalla();
    evA0 = BTN_NADA;
    return;
  }

  switch (vista) {
    case V_BIENVENIDA:
      if (evA0 == BTN_CORTO) cambiar(reinicioEnSesion ? V_REINICIO : V_INICIO);
      break;

    case V_REINICIO:
      if (evA0 == BTN_CORTO) { reinicioEnSesion = false; marcarSesion(false); cambiar(V_INICIO); }
      break;

    case V_INICIO:
      if (evA0 == BTN_CORTO) entrarUsuario(V_INICIO);
      break;

    case V_USUARIO:
      if (evA1 == BTN_CORTO) {
        uint8_t a = moverCursor(curUsr, 2);
        dibujarOpcionUsr(a);
        dibujarOpcionUsr(curUsr);
      }
      if (evA0 == BTN_CORTO) {
        if (!movUsuarioOk) { curCmPrep = 0; comodoEntrar(V_CALMOV_PREP); }
        else { modoPrep = curUsr == 0 ? 3 : 4; curPrep = 0; ajustarObjetivo(); cambiar(V_SES_PREP); }
      }
      break;

    case V_MENU:
      if (evA1 == BTN_CORTO) {
        uint8_t a = moverCursor(curMenu, N_MENU);
        dibujarCajaMenu(a, false);
        dibujarCajaMenu(curMenu, true);
      }
      if (evA0 == BTN_CORTO) {
        if (curMenu == 0) { curComp = 0; cambiar(V_COMPONENTES); }
        else { curCal = primeraCalPendiente(); cambiar(V_CAL_MENU); }
      }
      break;

    case V_COMPONENTES:
      if (evA1 == BTN_CORTO) { curComp ^= 1; dibujarBotonesComp(); }
      if (evA0 == BTN_CORTO) {
        if (curComp == 0) pruebaEntrar();
        else { curHerr = 0; cambiar(V_HERRAMIENTAS); }
      }
      break;

    case V_PRUEBA_MOTOR:
      pruebaTick();
      break;

    case V_HERRAMIENTAS:
      if (evA1 == BTN_CORTO) {
        uint8_t a = moverCursor(curHerr, 4);
        dibujarOpcionHerr(a);
        dibujarOpcionHerr(curHerr);
      }
      if (evA0 == BTN_CORTO) {
        switch (curHerr) {
          case 0: cambiar(V_DIAG_AS); break;
          case 1: cambiar(V_DIAG_CELDA); break;
          case 2: curManual = 0; cambiar(V_MANUAL_CFG); break;
          default: cambiar(V_RENDIMIENTO); break;
        }
      }
      break;

    case V_DIAG_AS:
      if (evA0 == BTN_CORTO && asEstado == AS_CON_IMAN) {
        asCeroDeg = asDeg();
        Serial.print(F("# AS5600 cero relativo (solo diagnostico) en raw=")); Serial.println(asRaw);
      }
      if (evA1 == BTN_CORTO) cambiar(V_HERRAMIENTAS);
      break;

    case V_DIAG_CELDA:
      if (evA0 == BTN_CORTO) {
        if (estadoHX() == HX_OK) taraIniciar();
        else avisar("No se puede tarar", textoFallaCelda(), V_DIAG_CELDA);
      }
      if (evA1 == BTN_CORTO) cambiar(V_HERRAMIENTAS);
      break;

    case V_MANUAL_CFG:
      if (evA1 == BTN_CORTO) { curManual ^= 1; dibujarOpcionManual(0); dibujarOpcionManual(1); }
      if (evA0 == BTN_CORTO) {
        if (curManual == 0) {
          nivelPwmManual = (nivelPwmManual + 1) % N_NIVELES_PWM;
          dibujarOpcionManual(0);
        } else {
          manualReiniciar();
          cambiar(V_MANUAL);
        }
      }
      break;

    case V_MANUAL:
      procesarManual();
      logManual();
      break;

    case V_RENDIMIENTO:
      if (evA0 == BTN_CORTO) { est.gapD4Max = est.gapD4Sesion = 0; est.reposoMs = 0; est.loopMaxUs = 0; }
      if (evA1 == BTN_CORTO) cambiar(V_HERRAMIENTAS);
      break;

    case V_CAL_MENU:
      if (evA1 == BTN_CORTO) {
        uint8_t a = moverCursor(curCal, 3);
        dibujarOpcionCal(a);
        dibujarOpcionCal(curCal);
      }
      if (evA0 == BTN_CORTO) {
        if (curCal == 0) {
          if (!HX711_INSTALADO) avisar("HX711", "no instalado", V_CAL_MENU);
          else CalHX::iniciar();
        } else if (curCal == 1) {
          if (!AS5600_INSTALADO) avisar("AS5600", "no instalado", V_CAL_MENU);
          else calEncIniciar();
        } else {
          if (!angCalValida) avisar("Primero calibre", "el encoder (2.2)", V_CAL_MENU);
          else { curCmPrep = 0; cambiar(V_CALMOV_PREP); }
        }
      }
      break;

    case V_CALENC:
      calEncTick();
      break;

    case V_CALMOV_PREP:
      if (evA1 == BTN_CORTO) { curCmPrep ^= 1; dibujarOpcionCmPrep(0); dibujarOpcionCmPrep(1); }
      if (evA0 == BTN_CORTO) {
        if (curCmPrep == 0) {
          const char *m = motivoNoCalMov();
          if (m) avisar("No se puede comenzar", m, V_CALMOV_PREP);
          else calMovIniciar();
        } else if (modoUsuario && angRefHecha && anguloOk() && fabs(angRef()) > ANG_TARA_MAX_DEG) {
          if (angRef() > 0.0f) avisar("Estira el dedo", "y luego tara", V_CALMOV_PREP);
          else avisar("Dobla un poco el dedo", "y luego tara", V_CALMOV_PREP);
        } else if (modoUsuario && !angRefHecha && anguloOk() && fabs(omegaDps) > 3.0f * W_QUIETO_DPS) {
          avisar("Deja el dedo quieto", "y luego tara", V_CALMOV_PREP);
        } else if (modoUsuario && !angRefHecha && fuerzaValida() && fFilt > F_INICIAL_MAX_N + 0.5f) {
          avisar("Suelta un poco el cable", "y luego tara", V_CALMOV_PREP);
        } else {
          bool okF = estadoHX() == HX_OK && celdaCalibrada;
          if (okF) taraIniciar();
          float antes = anguloOk() ? angFilt : 0.0f;
          bool okA = tararAngulo();
          if (okA && modoUsuario) {
            if (!angRefHecha) { angRefHecha = true; angRefOff = 0.0f; Serial.println(F("# Primera tara: referencia angular fijada")); }
            else { angRefOff += antes; Serial.print(F("# Tara: cero corrido ")); Serial.print(angRefOff, 1); Serial.println(F(" deg desde la referencia")); }
          }
          if (!okF) avisar("No se pudo tarar", textoFallaCelda(), V_CALMOV_PREP);
          else if (!okA) avisar("No se pudo tarar", "Sin lectura de ángulo", V_CALMOV_PREP);
        }
      }
      break;

    case V_CALMOV:
      calMovTick();
      break;

    case V_CALMOV_FIN:
      if (evA1 == BTN_CORTO && !modoUsuario) { pagCalFin ^= 1; redibujar = true; }
      if (evA0 == BTN_CORTO) {
        curMenu = 1; curUsr = 0;
        if (modoUsuario) movUsuarioOk = true;
        cambiar(menuBase());
      }
      break;

    case V_SES_PREP:
      if (evA1 == BTN_CORTO) {
        uint8_t a = moverCursor(curPrep, 4);
        dibujarOpcionPrep(a);
        dibujarOpcionPrep(curPrep);
      }
      if (evA0 == BTN_CORTO) {
        switch (curPrep) {
          case 0: {
            const char *m = motivoNoSesion(modoPrep);
            if (m) avisar("No se puede iniciar", m, V_SES_PREP);
            else if (modoUsuario) cambiar(V_CONFORT);
            else sesionIniciar(modoPrep);
            break;
          }
          case 1:
            if (modoPrep == 3) idxReps = (idxReps + 1) % N_REPS_OPC;
            else nivelRes = (nivelRes + 1) % N_NIVELES_RES;
            dibujarOpcionPrep(1);
            break;
          case 2:
            siguienteObjetivo();
            dibujarOpcionPrep(2);
            break;
          default:
            if (estadoHX() == HX_OK && celdaCalibrada) taraIniciar();
            else avisar("No se puede tarar", textoFallaCelda(), V_SES_PREP);
            break;
        }
      }
      break;

    case V_SESION:
      sesionTick();
      break;

    case V_SES_FIN:
      if (ses.finPag == 1) {
        if (evA0 == BTN_CORTO) cambiar(menuBase());
        else if (evA1 == BTN_CORTO) { ses.finPag = 2; redibujar = true; }
      } else if (evA0 == BTN_CORTO) cambiar(menuBase());
      break;

    case V_COMODO:
      comodoTick();
      break;

    case V_CONFORT:
      if (confortCal) {
        if (evA1 == BTN_CORTO) comodoEntrar(V_CALMOV_PREP);
        else if (evA0 == BTN_CORTO) { confortCal = false; curCmPrep = 0; cambiar(V_CALMOV_PREP); }
        break;
      }
      if (ajIni) {
        if (ajusteInicioTick()) break;
        const char *m = motivoNoSesion(modoPrep);
        if (m) avisar("No se puede iniciar", m, V_SES_PREP);
        else sesionIniciar(modoPrep);
        break;
      }
      if (evA1 == BTN_CORTO) comodoEntrar(V_CONFORT);
      else if (evA0 == BTN_CORTO) ajusteInicioEmpezar();
      break;

    case V_STOP:
      procesarParada();
      break;

    case V_MENSAJE:
      if (evA0 == BTN_CORTO) cambiar(vistaRetorno);
      break;
  }
}

// Comandos por el monitor serie
char serBuf[24];
uint8_t serLen = 0;

void imprimirInfo() {
  Serial.println(F("# ---- Calibraciones ----"));
  Serial.print(F("# Celda: ")); Serial.print(celdaCalibrada ? F("calibrada, c/N=") : F("SIN CALIBRAR "));
  Serial.print(hxCuentasPorN, 2); Serial.print(F(" tara=")); Serial.println(hxTara);
  Serial.print(F("# Encoder AS5600: "));
  if (angCalValida) { Serial.print(F("raw0=")); Serial.print(calAng.raw0); Serial.print(F(" signo=")); Serial.println(calAng.signo); }
  else Serial.println(F("SIN CALIBRAR"));
  Serial.print(F("# Perfil: "));
  if (perfilValido) {
    Serial.print(F("ang_ini=")); Serial.print(perfil.angIni, 1);
    Serial.print(F(" ang_max_prom=")); Serial.print(perfil.angMaxProm, 1);
    Serial.print(F(" ang_lim=")); Serial.print(perfil.angLim, 1);
    Serial.print(F(" K=")); Serial.print(perfil.kCable, 2);
    Serial.print(F(" r2=")); Serial.print(perfil.kR2, 2);
    Serial.print(F(" cable=")); Serial.print(perfil.cableSigno);
    Serial.print(F(" f_resist=")); Serial.print(perfil.fResistProm, 2);
    Serial.print(F(" vel_max=")); Serial.println(perfil.velMaxProm, 0);
  } else Serial.println(F("SIN CALIBRAR"));
  Serial.print(F("# Rutina: reps=")); Serial.print(repsConfiguradas());
  Serial.print(F(" objetivo=")); Serial.print(objetivoConfigurado(), 0);
  Serial.print(F(" F_res(modo04, nivel ")); Serial.print(nivelRes + 1); Serial.print(F(")="));
  Serial.println(fResCalculada(nivelRes), 2);
  Serial.print(F("# Signo encoder motor en uso=")); Serial.println(encSigno);
}

void imprimirFrecuencias() {
  Serial.println(F("# ---- Tiempo real (ultimo segundo) ----"));
  Serial.print(F("# ciclo_hz=")); Serial.print(est.hzLoop, 0);
  Serial.print(F(" ciclo_max_ms=")); Serial.println(est.loopMaxUs / 1000.0f, 2);
  Serial.print(F("# as5600_hz=")); Serial.print(est.hzAS, 1);
  Serial.print(F(" hx711_hz=")); Serial.print(est.hzHX, 1);
  Serial.print(F(" lazo_vel_hz=")); Serial.print(est.hzVel, 0);
  Serial.print(F(" pi_tension_hz=")); Serial.print(est.hzCtrlF, 1);
  Serial.print(F(" log_hz=")); Serial.println(est.hzLog, 1);
  Serial.print(F("# D4: intervalo_max_entre_revisiones_us=")); Serial.print(est.gapD4Max);
  Serial.print(F(" (en_sesion=")); Serial.print(est.gapD4Sesion);
  Serial.print(F(") ultima_parada_reposo_ms=")); Serial.println(est.reposoMs);
}

bool puedeExportar() {
  switch (vista) {
    case V_SESION: case V_CALMOV: case V_STOP: case V_MANUAL: case V_PRUEBA_MOTOR: case V_COMODO: case V_CONFORT: return false;
    default: return true;
  }
}

// Espejo de la pantalla hacia el panel web
char espLin[160];
uint16_t espLinLen = 0;
uint8_t espLinFila = 255;
uint8_t espFila = 0;
float espPresupuesto = 0.0f;
unsigned long espT = 0;

uint16_t espCodificarFila(uint8_t y) {
  uint8_t x0 = espMin[y], x1 = espMax[y];
  uint16_t n = snprintf(espLin, sizeof(espLin), "~F,%u,%u,", y, x0);
  uint16_t x = x0;
  while (x <= x1 && n < ESP_LINEA_MAX) {
    uint8_t b = espFB[y * (ESP_W / 2) + (x >> 1)], i = (x & 1) ? b >> 4 : b & 15;
    uint16_t largo = 1;
    while (x + largo <= x1) {
      uint16_t xb = x + largo;
      uint8_t bb = espFB[y * (ESP_W / 2) + (xb >> 1)];
      if (((xb & 1) ? bb >> 4 : bb & 15) != i) break;
      largo++;
    }
    espLin[n++] = 'A' + i;
    if (largo > 1) n += snprintf(espLin + n, sizeof(espLin) - n, "%u", (unsigned)largo);
    x += largo;
  }
  espLin[n++] = '\n';
  if (x > x1) { espMin[y] = 255; espMax[y] = 0; }
  else espMin[y] = (uint8_t)x;
  return n;
}

unsigned long espTLatido = 0;
bool espCuadroAbierto = false;
const uint8_t ESP_FILAS_GRANDE = 16;
uint8_t espGrande[ESP_H / 8];
bool espGrandeActivo = false;
void espejoMarcarGrande() {
  uint8_t n = 0;
  for (uint8_t y = 0; y < ESP_H; y++) if (espMin[y] <= espMax[y]) n++;
  if (n < ESP_FILAS_GRANDE) return;
  for (uint8_t y = 0; y < ESP_H; y++) {
    if (espMin[y] <= espMax[y]) espGrande[y >> 3] |= 1 << (y & 7);
    else espGrande[y >> 3] &= ~(1 << (y & 7));
  }
  espGrandeActivo = true;
  Serial.println(F("~G"));
}
void espejoFilaEnviada(uint8_t y) {
  if (!espGrandeActivo) return;
  espGrande[y >> 3] &= ~(1 << (y & 7));
  for (uint8_t i = 0; i < ESP_H / 8; i++) if (espGrande[i]) return;
  espGrandeActivo = false;
  Serial.println(F("~V"));
}
void espejoTick() {
  if (!espejoActivo) return;
  unsigned long t = millis();
  bool motorEnUso = vista == V_CALMOV || vista == V_SESION || vista == V_COMODO;
  float ritmo = ESP_BYTES_POR_MS * (diagOn ? 0.5f : 1.0f) * (motorEnUso ? 0.5f : 1.0f);
  espPresupuesto = fminf(espPresupuesto + (t - espT) * ritmo, motorEnUso ? 150.0f : 400.0f);
  espT = t;
  for (uint8_t vueltas = 0; vueltas < (motorEnUso ? 2 : 16); vueltas++) {
    if (!espLinLen) {
      for (uint8_t i = 0; i < espNPal && !espLinLen; i++) if (espPalNuevo[i]) {
        espPalNuevo[i] = false;
        espLinLen = snprintf(espLin, sizeof(espLin), "~P,%u,%u\n", i, espPal[i]);
        espLinFila = 255;
      }
      if (!espGrandeActivo) espejoMarcarGrande();
      for (uint8_t k = 0; !espLinLen && k < ESP_H; k++) {
        uint8_t y = espFila;
        if (espMin[y] <= espMax[y]) { espLinLen = espCodificarFila(y); espLinFila = y; }
        if (espMin[y] > espMax[y]) espFila = (espFila + 1) % ESP_H;
      }
      if (!espLinLen) {
        if (espCuadroAbierto) {
          espCuadroAbierto = false; espTLatido = t;
          if (espGrandeActivo) { espGrandeActivo = false; Serial.println(F("~V")); }
          return;
        }
        if (t - espTLatido >= 1000) { espTLatido = t; Serial.println(F("~K")); }
        return;
      }
    }
    if (espPresupuesto < espLinLen) return;
    Serial.write((const uint8_t *)espLin, espLinLen);
    espCuadroAbierto = true;
    espTLatido = t;
    if (espLinFila < ESP_H && espMin[espLinFila] > espMax[espLinFila]) espejoFilaEnviada(espLinFila);
    espPresupuesto -= espLinLen;
    espLinLen = 0;
  }
}

void espejoEncender(bool on) {
  espejoActivo = on && ESPEJO_DISPONIBLE;
  espLinLen = 0;
  espGrandeActivo = false;
  if (!espejoActivo) return;
  Serial.println(F("~R"));
  for (uint8_t i = 0; i < espNPal; i++) espPalNuevo[i] = true;
  espTodoSucio();
}

// Comandos que llegan desde el panel
void comandoSerieMain(char *l) {
  while (*l == ' ') l++;
  if (!strncmp(l, "HORA ", 5)) {
    relojBase = strtoul(l + 5, nullptr, 10);
    relojMs = millis();
    Serial.println(F("#HORA_OK"));
    return;
  }
  if (!strcmp(l, "VERSION")) {
    Serial.print(F("#VERSION,")); Serial.print(VERSION_JIMMY); Serial.println(ESPEJO_DISPONIBLE ? F(",espejo") : F(",sin_espejo"));
    return;
  }
  if (!strcmp(l, "ESPEJO 1")) { Serial.println(F("#ESPEJO_OK")); espejoEncender(true); return; }
  if (!strcmp(l, "ESPEJO 0")) { espejoEncender(false); Serial.println(F("#ESPEJO_OFF")); return; }
  if (!strcmp(l, "PANTALLA")) { if (espejoActivo) espTodoSucio(); return; }
  if (!strncmp(l, "BTN ", 4)) {
    const char *b = l + 4;
    if      (!strcmp(b, "A0"))  pcEvA0 = BTN_CORTO;
    else if (!strcmp(b, "A0L")) pcEvA0 = BTN_LARGO;
    else if (!strcmp(b, "A1"))  pcEvA1 = BTN_CORTO;
    else if (!strcmp(b, "A1L")) pcEvA1 = BTN_LARGO;
    else if (!strcmp(b, "A0+")) pcA0Hasta = millis() + T_PC_SOSTENIDO_MS;
    else if (!strcmp(b, "A0-")) pcA0Hasta = 0;
    return;
  }
  if (!strcmp(l, "DIAG 1")) {
    diagOn = true;
    Serial.print(F("#DIAG_OK ")); Serial.println(VERSION_JIMMY);
    Serial.println(F("Z,t_ms,vista,estado,fase,ang,omega,F,Fpred,Fref,enc,vmotor,ref,refR,ff,pwm,rc,k,sentido,pausa,votos,sondeo,loop_hz,loop_max_ms"));
    return;
  }
  if (!strcmp(l, "DIAG 0")) { diagOn = false; Serial.println(F("#DIAG_OFF")); return; }
  if (!strcmp(l, "STOP")) {
    if (vista == V_COMODO && !paradaEnclavada) { motorCorteInmediato(); d4Listo = true; return; }
    if (!paradaEnclavada) { motorCorteInmediato(); pararSeguro("Botón PC"); }
    return;
  }
  if (!strcmp(l, "ADMIN")) {
    if ((vista == V_INICIO || modoUsuario) && puedeExportar()) entrarAdmin(true);
    return;
  }
  if (!strcmp(l, "MODO")) {
    if (!puedeExportar()) return;
    if (vista == V_INICIO || modoUsuario) entrarAdmin(true);
    else if (enMenuAdmin()) entrarUsuario(vista);
    return;
  }
  if (!strcmp(l, "USUARIO")) {
    if ((enMenuAdmin() || vista == V_INICIO) && puedeExportar()) entrarUsuario(vista);
    return;
  }
  if (!strcmp(l, "EXPORTAR")) {
    if (puedeExportar()) histExportar();
    else Serial.println(F("#OCUPADO"));
    return;
  }
  if (!strcmp(l, "BORRAR_HISTORIAL")) {
    if (!puedeExportar()) { Serial.println(F("#OCUPADO")); return; }
    histBorrar();
    Serial.println(F("#HISTORIAL_BORRADO"));
    return;
  }
  switch (l[0]) {
    case 'h':
      Serial.println(F("# Comandos: i = calibraciones, f = frecuencias/latencias, r = reiniciar estadisticas"));
      Serial.println(F("# EXPORTAR = historial de sesiones, HORA <unix> = poner reloj, BORRAR_HISTORIAL"));
      Serial.println(F("# Dentro de 2.1 (celda): m <g> = masa exacta, i = info"));
      break;
    case 'i': imprimirInfo(); break;
    case 'f': imprimirFrecuencias(); break;
    case 'r':
      est.gapD4Max = est.gapD4Sesion = 0;
      est.reposoMs = 0;
      Serial.println(F("# Estadisticas reiniciadas"));
      break;
    default: break;
  }
}

void leerSerieMain() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serLen) { serBuf[serLen] = 0; comandoSerieMain(serBuf); serLen = 0; }
    } else if (serLen < sizeof(serBuf) - 1) serBuf[serLen++] = ch;
  }
}

// Calibración de la celda: tara y una masa conocida
namespace CalHX {
const uint16_t C_NEGRO    = ::C_FONDO;
const uint16_t C_BLANCO   = ::C_BLANCO;
const uint16_t C_GRIS     = ::C_GRIS;
const uint16_t C_GRIS_OSC = ::C_PANEL;
const uint16_t C_CIAN     = ::C_MAGENTA;
const uint16_t C_AMARILLO = ::C_AMARILLO;
const uint16_t C_VERDE    = ::C_VERDE;
const uint16_t C_ROJO     = ::C_ROJO;
const uint16_t C_NARANJA  = ::C_NARANJA;

bool botonStopFisico() { ::vigilanteStop(); return ::botonStopFisico(); }

enum Estado : uint8_t { E_INICIO, E_TARA, E_MASA, E_RESULTADO, E_VERIFICAR };
const float MASAS_G[] = {50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f};
const uint8_t N_MASAS = sizeof(MASAS_G) / sizeof(MASAS_G[0]);
const uint8_t MASA_INICIAL_IDX = 3;

const uint8_t N_TARA     = 20;
const uint8_t N_CAPTURA  = 20;
const uint8_t MAX_PUNTOS = 6;
const uint8_t VENTANA    = 10;
const int32_t UMBRAL_ESTABLE_MIN = 200;
const float   FACTOR_RUIDO = 6.0f;

const float F_LIMITE_N = 25.0f;
const float G_STD      = 9.80665f;
const uint32_t T_SIN_RESPUESTA_MS = 1000;

const uint32_t CAL_MAGIC = 0xCE11A711;
struct CalibCelda { uint32_t magic; long offset; float factor; };

bool hxOk = false, hxSat = false, hxNuevo = false;
int32_t hxRaw = 0;
unsigned long hxUltimoMs = 0, hxUltimoUs = 0;
float hxTasaHz = 0.0f;

int32_t ventanaBuf[VENTANA];
uint8_t ventanaIdx = 0, ventanaLlena = 0;

bool hxListo() { return digitalRead(PIN_HX_DOUT) == LOW; }

int32_t hxLeerRaw() {
  uint32_t v = 0;
  noInterrupts();
  for (uint8_t i = 0; i < 24; i++) {
    digitalWrite(PIN_HX_SCK, HIGH);
    delayMicroseconds(1);
    v = (v << 1) | (digitalRead(PIN_HX_DOUT) ? 1UL : 0UL);
    digitalWrite(PIN_HX_SCK, LOW);
    delayMicroseconds(1);
  }
  digitalWrite(PIN_HX_SCK, HIGH);
  delayMicroseconds(1);
  digitalWrite(PIN_HX_SCK, LOW);
  interrupts();
  if (v & 0x800000UL) v |= 0xFF000000UL;
  return (int32_t)v;
}

void ventanaReiniciar() { ventanaIdx = 0; ventanaLlena = 0; }

void ventanaAgregar(int32_t v) {
  ventanaBuf[ventanaIdx] = v;
  ventanaIdx = (ventanaIdx + 1) % VENTANA;
  if (ventanaLlena < VENTANA) ventanaLlena++;
}

float ventanaMedia() {
  if (!ventanaLlena) return hxRaw;
  int64_t s = 0;
  for (uint8_t i = 0; i < ventanaLlena; i++) s += ventanaBuf[i];
  return (float)s / ventanaLlena;
}

int32_t ventanaPicoPico() {
  if (ventanaLlena < 2) return 0x7FFFFFFF;
  int32_t mn = ventanaBuf[0], mx = ventanaBuf[0];
  for (uint8_t i = 1; i < ventanaLlena; i++) {
    if (ventanaBuf[i] < mn) mn = ventanaBuf[i];
    if (ventanaBuf[i] > mx) mx = ventanaBuf[i];
  }
  return mx - mn;
}

void hxPoll() {
  if (!hxListo()) return;
  int32_t r = hxLeerRaw();
  unsigned long ahoraUs = micros();
  if (hxUltimoUs != 0) {
    float hz = 1e6f / (ahoraUs - hxUltimoUs);
    hxTasaHz = (hxTasaHz == 0.0f) ? hz : hxTasaHz + 0.1f * (hz - hxTasaHz);
  }
  hxUltimoUs = ahoraUs;
  hxUltimoMs = millis();
  hxSat = (r >= 0x7FFFFF || r <= -0x800000);
  hxRaw = r;
  hxNuevo = true;
  ventanaAgregar(r);
}

bool hxRespondiendo() { return millis() - hxUltimoMs < T_SIN_RESPUESTA_MS; }

int32_t taraCuentas = 0;
float ruidoTaraPP = 0.0f;
float factorCG = 0.0f;
bool calGuardada = false;

float masaG[MAX_PUNTOS];
float netoC[MAX_PUNTOS];
uint8_t nPuntos = 0;
uint8_t idxMasa = MASA_INICIAL_IDX;
float masaSerie = 0.0f;
float errMaxG = 0.0f;

float masaElegida() { return masaSerie > 0.0f ? masaSerie : MASAS_G[idxMasa]; }

int32_t umbralEstable() {
  int32_t u = (int32_t)(FACTOR_RUIDO * ruidoTaraPP);
  return u < UMBRAL_ESTABLE_MIN ? UMBRAL_ESTABLE_MIN : u;
}

bool lecturaEstable() {
  return ventanaLlena >= VENTANA && !hxSat && ventanaPicoPico() <= umbralEstable();
}

float netoActual() { return ventanaMedia() - taraCuentas; }
float gramosActual() { return factorCG != 0.0f ? netoActual() / factorCG : NAN; }
float newtonsActual() { return gramosActual() * G_STD / 1000.0f; }

void cargarEEPROM() {
  CalibCelda c;
  EEPROM.get(0, c);
  calGuardada = (c.magic == CAL_MAGIC && c.factor != 0.0f && !isnan(c.factor));
  if (calGuardada) {
    factorCG = c.factor;
    taraCuentas = c.offset;
  }
}

void guardarEEPROM() {
  CalibCelda c = {CAL_MAGIC, (long)taraCuentas, factorCG};
  EEPROM.put(0, c);
  calGuardada = true;
}

void calcularFactor() {
  double sxy = 0, sxx = 0;
  for (uint8_t i = 0; i < nPuntos; i++) {
    sxy += (double)netoC[i] * masaG[i];
    sxx += (double)masaG[i] * masaG[i];
  }
  factorCG = (sxx > 0) ? (float)(sxy / sxx) : 0.0f;
  errMaxG = 0.0f;
  for (uint8_t i = 0; i < nPuntos; i++) {
    float e = fabs(netoC[i] / factorCG - masaG[i]);
    if (e > errMaxG) errMaxG = e;
  }
}

bool promediar(uint8_t n, int32_t &prom, float &pp, const char *texto) {
  screen.fillRect(0, 76, 160, 28, C_NEGRO);
  screen.textoFondo(4, 78, texto, C_AMARILLO, C_NEGRO);
  int64_t suma = 0;
  int32_t mn = 0, mx = 0;
  for (uint8_t i = 0; i < n; i++) {
    unsigned long t = millis();
    while (!hxListo()) {
      if (botonStopFisico()) return false;
      if (millis() - t > T_SIN_RESPUESTA_MS) return false;
    }
    if (botonStopFisico()) return false;
    int32_t r = hxLeerRaw();
    if (r >= 0x7FFFFF || r <= -0x800000) return false;
    suma += r;
    if (i == 0 || r < mn) mn = r;
    if (i == 0 || r > mx) mx = r;
    int16_t w = (int16_t)(150L * (i + 1) / n);
    screen.fillRect(5, 92, w, 8, C_VERDE);
    screen.fillRect(5 + w, 92, 150 - w, 8, C_GRIS_OSC);
  }
  prom = (int32_t)(suma / n);
  pp = (float)(mx - mn);
  hxUltimoMs = millis();
  ventanaReiniciar();
  return true;
}

Estado estado = E_INICIO;

char *fmtF(char *buf, float v, int8_t ancho, uint8_t dec) {
  if (isnan(v)) { strcpy(buf, "--"); return buf; }
  dtostrf(v, ancho, dec, buf);
  return buf;
}

void titulo(const char *t) { ::uiEncabezado(t, ::C_MAGENTA); }

void pie(const char *l1, const char *l2) { ::uiPie2(l1, l2); }

void mensajeBreve(const char *l1, const char *l2, uint16_t color) {
  screen.fillScreen(C_NEGRO);
  screen.textoCentrado(40, l1, color, C_NEGRO, 2);
  screen.textoCentrado(70, l2, C_BLANCO, C_NEGRO);
  unsigned long inicioMensaje = millis();
  while (millis() - inicioMensaje < 1400) {
    if (botonStopFisico()) return;
  }
}

void barra(int16_t y, float p, uint16_t color) {
  if (isnan(p)) p = 0;
  p = constrain(p, 0.0f, 1.0f);
  int16_t w = (int16_t)(p * 150);
  screen.fillRect(5, y, w, 8, color);
  screen.fillRect(5 + w, y, 150 - w, 8, C_GRIS_OSC);
}

void entrarInicio() {
  estado = E_INICIO;
  char buf[28], n1[12];
  titulo("2.1 CALIBRAR CELDA");
  hxOk = hxRespondiendo();
  if (hxOk) {
    screen.textoFondo(4, 18, "HX711: OK", C_VERDE, C_NEGRO);
    snprintf(buf, sizeof(buf), "Tasa: %s Hz", fmtF(n1, hxTasaHz, 1, 1));
    screen.textoFondo(4, 30, buf, C_BLANCO, C_NEGRO);
  } else {
    screen.textoFondo(4, 18, "HX711: NO RESPONDE", C_ROJO, C_NEGRO);
    screen.textoFondo(4, 30, "Revise DT->A2, SCK->A3,", C_BLANCO, C_NEGRO);
    screen.textoFondo(4, 40, "VCC 5V y GND.", C_BLANCO, C_NEGRO);
  }
  if (calGuardada) {
    snprintf(buf, sizeof(buf), "Guardada: %s c/g", fmtF(n1, factorCG, 1, 2));
    screen.textoFondo(4, 56, buf, C_AMARILLO, C_NEGRO);
  } else {
    screen.textoFondo(4, 56, "Sin calibración guardada", C_NARANJA, C_NEGRO);
  }
  screen.textoFondo(4, 72, "Celda 10 kg, límite 25 N", C_GRIS, C_NEGRO);
  screen.textoFondo(4, 82, "(unos 2,5 kg colgados)", C_GRIS, C_NEGRO);
  if (!hxOk) pie("A0:Reintentar", "A1(m):Menú  D4:STOP");
  else pie(calGuardada ? "A0:Calibrar A1:Verificar" : "A0:Calibrar", "A1(m):Menú  D4:STOP");
}

void entrarTara() {
  estado = E_TARA;
  nPuntos = 0;
  masaSerie = 0.0f;
  titulo("PASO 1/2: TARA");
  screen.textoFondo(4, 18, "Celda montada y cable en", C_BLANCO, C_NEGRO);
  screen.textoFondo(4, 28, "sus guías, SIN masa.", C_BLANCO, C_NEGRO);
  pie("A0:Tarar  A0(m):Volver", "A1(m):Menú  D4:STOP");
}

void camposTara() {
  char buf[28];
  snprintf(buf, sizeof(buf), "Raw  : %ld", (long)hxRaw);
  screen.textoFondo(4, 46, buf, C_AMARILLO, C_NEGRO, 1, 26);
  int32_t pp = ventanaPicoPico();
  if (pp == 0x7FFFFFFF) snprintf(buf, sizeof(buf), "Ruido: --");
  else snprintf(buf, sizeof(buf), "Ruido: %ld c p-p", (long)pp);
  screen.textoFondo(4, 58, buf, C_BLANCO, C_NEGRO, 1, 26);
  screen.textoFondo(4, 78, hxSat ? "SATURADO: revise cables" : "", C_ROJO, C_NEGRO, 1, 26);
}

void entrarMasa() {
  estado = E_MASA;
  char buf[28];
  snprintf(buf, sizeof(buf), "PASO 2/2: MASA %u", nPuntos + 1);
  titulo(buf);
  screen.textoFondo(4, 18, "Cuelgue la masa del cable", C_BLANCO, C_NEGRO);
  screen.textoFondo(4, 28, "y espere ESTABLE.", C_BLANCO, C_NEGRO);
  pie("A0:Capturar  A1:Masa", nPuntos ? "A0(m):Result. A1(m):Menú" : "A0(m):Tara  A1(m):Menú");
}

void camposMasa() {
  char buf[28], n1[12];
  snprintf(buf, sizeof(buf), "Masa : %s g%s", fmtF(n1, masaElegida(), 1, 1),
           masaSerie > 0.0f ? " (serie)" : "");
  screen.textoFondo(4, 42, buf, C_CIAN, C_NEGRO, 1, 26);
  snprintf(buf, sizeof(buf), "Neto : %ld c", (long)netoActual());
  screen.textoFondo(4, 54, buf, C_BLANCO, C_NEGRO, 1, 26);
  if (factorCG != 0.0f) {
    snprintf(buf, sizeof(buf), "Aprox: %s g", fmtF(n1, gramosActual(), 1, 1));
    screen.textoFondo(4, 66, buf, C_GRIS, C_NEGRO, 1, 26);
  }
  if (hxSat) screen.textoFondo(4, 80, "SATURADO", C_ROJO, C_NEGRO, 1, 26);
  else if (factorCG != 0.0f && newtonsActual() > F_LIMITE_N)
    screen.textoFondo(4, 80, "SOBRE 25 N: quite masa", C_ROJO, C_NEGRO, 1, 26);
  else if (lecturaEstable()) screen.textoFondo(4, 80, "ESTABLE", C_VERDE, C_NEGRO, 1, 26);
  else screen.textoFondo(4, 80, "esperando...", C_NARANJA, C_NEGRO, 1, 26);
  snprintf(buf, sizeof(buf), "Puntos: %u/%u", nPuntos, MAX_PUNTOS);
  screen.textoFondo(4, 92, buf, C_GRIS, C_NEGRO, 1, 26);
}

void entrarResultado() {
  estado = E_RESULTADO;
  char buf[28], n1[12], n2[12];
  snprintf(buf, sizeof(buf), "RESULTADO (%u punto%s)", nPuntos, nPuntos == 1 ? "" : "s");
  titulo(buf);
  snprintf(buf, sizeof(buf), "Factor: %s c/g", fmtF(n1, factorCG, 1, 2));
  screen.textoFondo(4, 17, buf, C_AMARILLO, C_NEGRO);
  snprintf(buf, sizeof(buf), "        %s c/N", fmtF(n1, factorCG * 1000.0f / G_STD, 1, 0));
  screen.textoFondo(4, 27, buf, C_AMARILLO, C_NEGRO);
  uint8_t mostrar = nPuntos < 4 ? nPuntos : 4;
  for (uint8_t i = 0; i < mostrar; i++) {
    uint8_t k = nPuntos - mostrar + i;
    float e = netoC[k] / factorCG - masaG[k];
    snprintf(buf, sizeof(buf), "%s g  err %s g", fmtF(n1, masaG[k], 6, 0), fmtF(n2, e, 1, 1));
    screen.textoFondo(4, 41 + i * 10, buf, C_BLANCO, C_NEGRO);
  }
  float maxMasa = 0;
  for (uint8_t i = 0; i < nPuntos; i++) if (masaG[i] > maxMasa) maxMasa = masaG[i];
  snprintf(buf, sizeof(buf), "Err max: %s g (%s%%)", fmtF(n1, errMaxG, 1, 1),
           fmtF(n2, maxMasa > 0 ? 100.0f * errMaxG / maxMasa : 0, 1, 1));
  screen.textoFondo(4, 84, buf, nPuntos > 1 && errMaxG > 0.02f * maxMasa ? C_NARANJA : C_VERDE, C_NEGRO);
  if (factorCG < 0)
    screen.textoFondo(4, 95, "Signo -: invierta A+/A-", C_NARANJA, C_NEGRO);
  pie("A0:Guardar  A1:+Punto", "A0(m):Reiniciar A1(m):Menú");
}

void entrarVerificar() {
  estado = E_VERIFICAR;
  char buf[28], n1[12];
  titulo("VERIFICAR");
  ventanaReiniciar();
  snprintf(buf, sizeof(buf), "%s c/g", fmtF(n1, factorCG, 1, 2));
  screen.textoFondo(80, 3, buf, C_GRIS, ::C_PANEL);
  pie("A0:Tara  A1:Inicio", "A1(m):Menú  D4:STOP");
}

void camposVerificar() {
  char buf[28], n1[12];
  float n = newtonsActual(), g = gramosActual();
  snprintf(buf, sizeof(buf), "%s N", fmtF(n1, n, 1, 2));
  screen.textoFondo(4, 18, buf, n > F_LIMITE_N ? C_ROJO : C_AMARILLO, C_NEGRO, 2, 12);
  snprintf(buf, sizeof(buf), "%s g", fmtF(n1, g, 1, 1));
  screen.textoFondo(4, 40, buf, C_BLANCO, C_NEGRO, 1, 26);
  barra(54, n / F_LIMITE_N, n > 0.8f * F_LIMITE_N ? C_ROJO : C_VERDE);
  snprintf(buf, sizeof(buf), "%d %% del límite de 25 N", (int)(100.0f * n / F_LIMITE_N));
  screen.textoFondo(4, 66, buf, C_GRIS, C_NEGRO, 1, 26);
  int32_t pp = ventanaPicoPico();
  if (pp != 0x7FFFFFFF && factorCG != 0.0f)
    snprintf(buf, sizeof(buf), "Ruido: %s g p-p", fmtF(n1, pp / fabs(factorCG), 1, 1));
  else snprintf(buf, sizeof(buf), "Ruido: --");
  screen.textoFondo(4, 80, buf, C_BLANCO, C_NEGRO, 1, 26);
  screen.textoFondo(4, 92, hxSat ? "SATURADO" : "Pruebe con otra masa", hxSat ? C_ROJO : C_GRIS, C_NEGRO, 1, 26);
}

void hacerTara() {
  int32_t prom;
  float pp;
  if (!promediar(N_TARA, prom, pp, "Tarando, no tocar...")) {
    if (botonStopFisico()) return;
    mensajeBreve("ERROR", "HX711 sin datos o saturado", C_ROJO);
    entrarInicio();
    return;
  }
  taraCuentas = prom;
  ruidoTaraPP = pp;
  Serial.print(F("# tara=")); Serial.print(taraCuentas);
  Serial.print(F(" ruido_pp=")); Serial.println(ruidoTaraPP, 0);
}

void capturarPunto() {
  if (!lecturaEstable()) {
    screen.textoFondo(4, 80, "Aún no estable...", C_NARANJA, C_NEGRO, 1, 26);
    return;
  }
  if (nPuntos >= MAX_PUNTOS) {
    entrarResultado();
    return;
  }
  int32_t prom;
  float pp;
  if (!promediar(N_CAPTURA, prom, pp, "Capturando, no tocar...")) {
    if (botonStopFisico()) return;
    mensajeBreve("ERROR", "HX711 sin datos o saturado", C_ROJO);
    entrarMasa();
    return;
  }
  float neto = (float)(prom - taraCuentas);
  if (fabs(neto) < 100) {
    mensajeBreve("SIN CAMBIO", "Cuelgue la masa del cable", C_NARANJA);
    entrarMasa();
    return;
  }
  masaG[nPuntos] = masaElegida();
  netoC[nPuntos] = neto;
  nPuntos++;
  masaSerie = 0.0f;
  calcularFactor();

  Serial.print(F("# punto ")); Serial.print(nPuntos);
  Serial.print(F(": masa_g=")); Serial.print(masaG[nPuntos - 1], 1);
  Serial.print(F(" neto=")); Serial.print(neto, 0);
  Serial.print(F(" factor_c_g=")); Serial.print(factorCG, 3);
  Serial.print(F(" err_max_g=")); Serial.println(errMaxG, 2);
  entrarResultado();
}

void imprimirCalibracion() {
  Serial.println(F("# ---- Calibracion de la celda ----"));
  Serial.print(F("# factor_c_g=")); Serial.println(factorCG, 4);
  Serial.print(F("# factor_c_N=")); Serial.println(factorCG * 1000.0f / G_STD, 2);
  Serial.print(F("# tara=")); Serial.println(taraCuentas);
  Serial.print(F("# guardada_en_EEPROM=")); Serial.println(calGuardada ? F("si") : F("no"));
  Serial.print(F("# Para fijarla en el controlador (opcional): const float HX_CUENTAS_POR_N = "));
  Serial.print(factorCG * 1000.0f / G_STD, 2); Serial.println(F("f;"));
}

char cmdBuf[24];
uint8_t cmdLen = 0;

void comandoSerie(char *l) {
  while (*l == ' ') l++;
  char c = l[0];
  float arg = atof(l + 1);
  if (c == 'm') {
    if (arg > 0) {
      masaSerie = arg;
      Serial.print(F("# proxima captura con masa_g=")); Serial.println(masaSerie, 2);
    } else Serial.println(F("# uso: m <gramos>, p. ej. m 523.4"));
  } else if (c == 'i') {
    imprimirCalibracion();
  }
}

void leerSerie() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen) { cmdBuf[cmdLen] = 0; comandoSerie(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = ch;
  }
}

unsigned long tSerie = 0;
void registrarSerie() {
  if (!hxNuevo || millis() - tSerie < 100) return;
  if (estado != E_MASA && estado != E_VERIFICAR && estado != E_TARA) return;
  tSerie = millis();
  Serial.print(millis()); Serial.print(',');
  Serial.print(hxRaw); Serial.print(',');
  Serial.print(netoActual(), 0); Serial.print(',');
  if (factorCG != 0.0f) { Serial.print(gramosActual(), 2); Serial.print(','); Serial.println(newtonsActual(), 3); }
  else Serial.println(F("nan,nan"));
}

bool activo = false;
unsigned long tCampos = 0;

bool activa() { return activo; }
void cancelar() { activo = false; }

void salir(Vista destino) {
  activo = false;
  motorDetener();
  ::cargarCalibracionCelda();
  ::hxUltimoMs = 0;
  ::hxUltimoUs = 0;
  ::hxTasaHz = 0.0f;
  ::hxSat = false;
  ::hxRepetidas = 0;
  ::taraEnCurso = false;
  ::hxVentanaN = 0;
  cambiar(destino);
}

void detenerPorStop() {
  activo = false;
  ::pararSeguro("Botón D4");
}

void iniciar() {
  motorDetener();
  if (paradaEnclavada || botonStopFisico()) return;
  activo = true;
  ignorarBotones = true;
  hxUltimoMs = 0; hxUltimoUs = 0; hxTasaHz = 0.0f;
  ventanaReiniciar();
  screen.fillScreen(C_NEGRO);
  screen.textoCentrado(40, "CELDA DE CARGA", C_CIAN, C_NEGRO, 1);
  screen.textoCentrado(56, "Iniciando...", C_BLANCO, C_NEGRO);
  unsigned long t = millis();
  while (millis() - t < 1200) {
    if (botonStopFisico()) { detenerPorStop(); return; }
    hxPoll();
  }
  cargarEEPROM();
  Serial.println(F("# 2.1 calibracion de la celda (modulo CalHX de V9)"));
  Serial.println(F("# Comandos: m <g> (masa exacta), i (info)"));
  Serial.println(F("t_ms,raw,neto,gramos,newtons"));
  if (calGuardada) imprimirCalibracion();
  entrarInicio();
}

void tick() {
  if (!activo) return;
  if (botonStopFisico()) { detenerPorStop(); return; }
  hxPoll();
  leerSerie();
  EventoBoton a0 = leerBoton(::btnA0);
  EventoBoton a1 = leerBoton(::btnA1);
  if (ignorarBotones) {
    if (::btnA0.estable == HIGH && ::btnA1.estable == HIGH) ignorarBotones = false;
    a0 = a1 = BTN_NADA;
  }
  if (a1 == BTN_LARGO) { salir(V_MENU); return; }
  if (estado != E_INICIO && !hxRespondiendo()) {
    mensajeBreve("HX711", "Sin respuesta", C_ROJO);
    if (botonStopFisico()) { detenerPorStop(); return; }
    entrarInicio();
    return;
  }

  switch (estado) {
    case E_INICIO:
      if (a0 == BTN_CORTO) {
        if (hxRespondiendo()) entrarTara();
        else entrarInicio();
      } else if (a1 == BTN_CORTO && calGuardada && hxRespondiendo()) {
        entrarVerificar();
      }
      break;

    case E_TARA:
      if (a0 == BTN_CORTO) {
        hacerTara();
        if (botonStopFisico()) { detenerPorStop(); return; }
        if (estado == E_TARA) entrarMasa();
      } else if (a0 == BTN_LARGO) entrarInicio();
      break;

    case E_MASA:
      if (a1 == BTN_CORTO) {
        masaSerie = 0.0f;
        idxMasa = (idxMasa + 1) % N_MASAS;
      } else if (a0 == BTN_LARGO) {
        if (nPuntos) entrarResultado();
        else entrarTara();
      } else if (a0 == BTN_CORTO) {
        capturarPunto();
        if (botonStopFisico()) { detenerPorStop(); return; }
      }
      break;

    case E_RESULTADO:
      if (a0 == BTN_CORTO) {
        if (factorCG == 0.0f) break;
        guardarEEPROM();
        imprimirCalibracion();
        mensajeBreve("GUARDADO", "El controlador ya la usa", C_VERDE);
        if (botonStopFisico()) { detenerPorStop(); return; }
        entrarVerificar();
      } else if (a1 == BTN_CORTO) {
        if (nPuntos < MAX_PUNTOS) entrarMasa();
      } else if (a0 == BTN_LARGO) {
        factorCG = 0.0f;
        cargarEEPROM();
        entrarTara();
      }
      break;

    case E_VERIFICAR:
      if (a0 == BTN_CORTO) {
        hacerTara();
        if (botonStopFisico()) { detenerPorStop(); return; }
        if (estado == E_VERIFICAR) entrarVerificar();
      } else if (a1 == BTN_CORTO) entrarInicio();
      break;
  }

  if (millis() - tCampos >= 120) {
    tCampos = millis();
    if (estado == E_TARA) camposTara();
    else if (estado == E_MASA) camposMasa();
    else if (estado == E_VERIFICAR) camposVerificar();
  }
  registrarSerie();
  hxNuevo = false;
}
}

// Setup y loop
void setup() {
  pinMode(PIN_MOTOR_ENA, OUTPUT);
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  motorEscribir(0);

  Serial.begin(115200);
  pinMode(PIN_BOTON_A0, INPUT_PULLUP);
  pinMode(PIN_BOTON_A1, INPUT_PULLUP);
  pinMode(PIN_STOP, INPUT_PULLUP);

  if (ENCODER_INSTALADO) {
    pinMode(PIN_MOTOR_ENCA, INPUT_PULLUP);
    pinMode(PIN_MOTOR_ENCB, INPUT_PULLUP);
    estadoPrevioEncoder = (digitalRead(PIN_MOTOR_ENCA) << 1) | digitalRead(PIN_MOTOR_ENCB);
    attachInterrupt(digitalPinToInterrupt(PIN_MOTOR_ENCA), isrEncoderMotor, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_MOTOR_ENCB), isrEncoderMotor, CHANGE);
  }
  pinMode(PIN_HX_DOUT, INPUT_PULLUP);
  pinMode(PIN_HX_SCK, OUTPUT);
  digitalWrite(PIN_HX_SCK, LOW);

  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(5000);

  screen.begin();
  cargarRotacion();
  cargarCalibracionCelda();
  cargarCalAng();
  cargarPerfil();
  cargarPorN();
  contarEncendido();
  histCargar();
  uint32_t marca;
  EEPROM.get(EE_SESION, marca);
  reinicioEnSesion = (marca == MAGIC_SESION);

  encUltimoMov = leerCuentasMotor();
  tMotorPrev = tUltimoMov = millis();
  velEncPrev = encRecoger();
  velTPrevUs = micros();
  tUltD4Us = micros();
  est.tVentana = millis();
  reiniciarCaches();

  Serial.print(F("# Jimmy V10 - guante de rehabilitacion IRB2002 G2 - monitor 115200 - ")); Serial.println(VERSION_JIMMY);
  Serial.print(F("# Celda: ")); Serial.println(celdaCalibrada ? F("calibrada (EEPROM)") : F("SIN CALIBRAR"));
  Serial.print(F("# Encoder AS5600: ")); Serial.println(angCalValida ? F("calibrado") : F("SIN CALIBRAR"));
  Serial.print(F("# Movimiento: ")); Serial.println(perfilValido ? F("aprendido") : F("SIN CALIBRAR"));
  Serial.println(MOTOR_HABILITADO ? F("# Motor habilitado") : F("# Motor DESHABILITADO"));
  if (reinicioEnSesion) Serial.println(F("# AVISO: el equipo se reinicio durante una sesion"));
  Serial.println(F("# Escriba h para ver los comandos"));

  ignorarBotones = true;
  tGuarda = millis();
  if (botonStopFisico()) pararSeguro("D4 activo al encender");
  pantallaLista = true;
}

// Cada vuelta: sensores, control, seguridad y pantalla
void loop() {
  unsigned long t0 = micros();

  vigilanteStop();
  if (stopPendiente) {
    stopPendiente = false;
    if (!paradaEnclavada) { CalHX::cancelar(); pararSeguro("Botón D4"); }
  }

  if (CalHX::activa()) {
    motorDetener();
    CalHX::tick();
    espejoTick();
    pantallaMantenimientoTick();
    return;
  }

  actualizarBotones();
  hxPoll();
  asTick();
  vigilarEncoder();
  leerSerieMain();
  if (pcEvA0 != BTN_NADA) { evA0 = pcEvA0; pcEvA0 = BTN_NADA; }
  if (pcEvA1 != BTN_NADA) { evA1 = pcEvA1; pcEvA1 = BTN_NADA; }

  procesar();
  sentidoTick();
  celdaCeroTick();
  lazoVelocidadTick();
  diagTick();
  motorActualizar();

  hxNuevoCtrl = false;
  asNuevo = false;
  evA0 = evA1 = BTN_NADA;

  if (!CalHX::activa()) actualizarPantalla();
  espejoTick();
  pantallaMantenimientoTick();
  estadisticasTick(micros() - t0);
}
