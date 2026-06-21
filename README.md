# Compensador de Avanço de Fase via LGR — Controle de Posição de Junta Robótica

Simulação e projeto de um **compensador de avanço de fase**, sintonizado via
**Lugar Geométrico das Raízes (LGR)**, para controle de posição angular de
uma junta robótica acionada por motor DC.

## Estrutura do repositório

```
.
├── src/
│   ├── simulation.py     # Script principal de simulação (LGR, Bode, degrau, distúrbio)
│   └── controller.c       # Implementação em firmware (equação de diferenças discretizada)
├── figures/                # Gráficos gerados pela simulação (criados ao executar o script)
├── requirements.txt
└── README.md
```

## Modelo da planta

Motor DC acoplado a uma junta, modelo de 2ª ordem (indutância desprezada):

```
G(s) = Theta(s)/Va(s) = Kt / [ s * (R*J*s + R*b + Kt*Ke) ] = 5 / [ s * (s + 5.5) ]
```

Parâmetros: R = 2.0 Ω, Kt = 0.1 N·m/A, Ke = 0.1 V·s/rad, J = 0.01 kg·m², b = 0.05 N·m·s/rad.

## Compensador projetado

```
C(s) = Kc * (s + zc) / (s + pc) = 28.8 * (s + 5.5) / (s + 19.2)
```

- O **zero** (zc = -5.5) cancela o polo lento da planta.
- O **polo** (pc = -19.2), mais rápido que o zero, garante a ação de avanço de fase
  (|zc| < |pc|), deslocando o LGR para a esquerda.
- O **ganho** Kc = 28.8 posiciona os polos de malha fechada dominantes em
  `sd = -9.6 ± j7.2` (ζ ≈ 0.8, ωn ≈ 12 rad/s).

## Requisitos de desempenho

| Métrica | Requisito | Obtido na simulação |
|---|---|---|
| Sobresinal (Mp) | < 5% | ≈ 1.5% |
| Tempo de assentamento (Ts) | < 1.5 s | ≈ 0.31 s |
| Erro em regime permanente (degrau) | 0 | 0 |

## Como executar

```bash
pip install -r requirements.txt
python src/simulation.py
```

O script gera, em `figures/`:

1. `01_lgr_planta_sem_compensacao.png` — LGR da planta original
2. `02_lgr_sistema_compensado.png` — LGR com o compensador de avanço
3. `03_bode_margens.png` — Diagrama de Bode com Margem de Ganho (GM) e Margem de Fase (PM)
4. `04_resposta_degrau.png` — Resposta ao degrau unitário (referência) em malha fechada
5. `05_rejeicao_disturbio.png` — Resposta a um distúrbio de torque em degrau na planta
6. `06_esforco_atuador.png` — Sinal de controle (esforço do atuador) para a referência em degrau

Um resumo numérico (Mp, Ts, GM, PM, pico de tensão do atuador) é impresso no terminal.

## Implementação em firmware

`src/controller.c` contém a discretização do compensador via **Transformada
Bilinear (Tustin)**, com período de amostragem `Ts = 0.01 s`:

```
C(z) = (b0 + b1*z^-1) / (1 + a1*z^-1)
y[n] = b0*x[n] + b1*x[n-1] - a1*y[n-1]

b0 =  27.0
b1 = -25.55
a1 = -0.8248
```

A função `calculate_compensator_output` executa apenas 2 multiplicações e 2
somas por ciclo, adequada para microcontroladores com recursos limitados.

## Dependências

- numpy
- matplotlib
- [python-control](https://python-control.readthedocs.io/)

## Referências

- Ogata, K. (2010). *Engenharia de Controle Moderno*. Pearson Education do Brasil.
- Dorf, R. C., & Bishop, R. H. (2011). *Sistemas de Controle Modernos*. LTC.
- Franklin, G. F., Powell, J. D., & Emami-Naeini, A. (2014). *Feedback Control of Dynamic Systems*. Pearson.
