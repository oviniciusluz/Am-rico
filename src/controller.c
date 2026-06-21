/**
 * controller.c
 * ============
 *
 * Implementação em firmware do compensador de avanço de fase, discretizado
 * via Transformada Bilinear (Tustin), Ts = 0.01 s (100 Hz de amostragem).
 *
 * Compensador contínuo (projetado via LGR):
 *   C(s) = 28.8 * (s + 5.5) / (s + 19.2)
 *
 * Discretizado:
 *   C(z) = (b0 + b1*z^-1) / (1 + a1*z^-1)
 *   y[n] = b0*x[n] + b1*x[n-1] - a1*y[n-1]
 *
 * Coeficientes (validados via control.sample_system(..., method="tustin")
 * em src/simulation.py):
 *   b0 =  27.0
 *   b1 = -25.55
 *   a1 = -0.8248
 */

#include <stdio.h>

#define B0  27.0f
#define B1 -25.55f
#define A1 -0.8248f   /* y[n] = ... - A1*y[n-1]  =>  + 0.8248*y[n-1] */

/* Variáveis de estado para armazenar valores anteriores */
static float x_prev = 0.0f; /* x[n-1] */
static float y_prev = 0.0f; /* y[n-1] */

/**
 * @brief Calcula a saída do compensador de avanço de fase.
 *
 * Implementa a equação de diferenças do compensador discretizado para um
 * ciclo de controle a cada Ts = 0.01 s.
 *
 * @param x_n Entrada atual do compensador (erro de posição).
 * @return Saída atual do compensador (sinal de controle, tensão Va).
 */
float calculate_compensator_output(float x_n)
{
    /* y[n] = B0*x[n] + B1*x[n-1] - A1*y[n-1] */
    float y_n = (B0 * x_n) + (B1 * x_prev) - (A1 * y_prev);

    /* Atualiza as variáveis de estado para a próxima iteração */
    x_prev = x_n;
    y_prev = y_n;

    return y_n;
}

/* Exemplo de uso (opcional, para teste) */
#ifdef CONTROLLER_TEST_MAIN
int main(void)
{
    float error_signal[] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
    int num_samples = sizeof(error_signal) / sizeof(error_signal[0]);

    printf("Simulacao do Compensador:\n");
    for (int i = 0; i < num_samples; i++)
    {
        float control_output = calculate_compensator_output(error_signal[i]);
        printf("Entrada x[%d]: %.4f, Saida y[%d]: %.4f\n",
               i, error_signal[i], i, control_output);
    }
    return 0;
}
#endif
