# Implementacao do LQR de roll com roda de tracao

Arquivos adaptados:

- Control.h / Control.cpp
- MPU6050_4_ESP32.h / MPU6050_4_ESP32.cpp
- NIDEC24H_4_ESP32.h / NIDEC24H_4_ESP32.cpp
- Exemplo_LQR_Roll.ino

## Estados do controlador

A ordem dos estados usada pelo LQR e:

```text
[x, x_dot, theta, theta_dot]
```

com:

- `x` em metros;
- `x_dot` em m/s;
- `theta` em radianos;
- `theta_dot` em rad/s.

## Ganho usado

```cpp
K = [-1.37411491, -1.07189533, -3.08336031, -0.31312817]
```

A lei implementada e:

```text
Tr = -K * [x, x_dot, theta, theta_dot]^T
```

## Encoder

Voce informou 1800 contagens por volta completa do eixo. Logo:

```text
m_por_contagem = 0.0425 * 2*pi / 1800 = 0.00014835 m/contagem
```

## Transmissao

Engrenagem/polia menor: 11.6 mm  
Engrenagem/polia maior: 52.9 mm

```text
i = 52.9 / 11.6 = 4.5603
```

Assumindo que a menor esta no motor e a maior no eixo:

```text
T_eixo = eta * i * T_motor
```

com `eta = 0.85` inicialmente.

## Teste de sinal

Se o monociclo cair mais rapido quando o controle for ligado, altere no `setup()`:

```cpp
controlSetSigns(&rollControl, 1, 1, -1, 1.0f);
```

Se a posicao da roda `x` aumenta no sentido oposto ao seu eixo positivo, altere `encoder_sign`:

```cpp
controlSetSigns(&rollControl, -1, 1, 1, 1.0f);
```

Se o angulo de roll aumenta para o lado oposto ao definido no modelo, altere `imu_sign`:

```cpp
controlSetSigns(&rollControl, 1, -1, 1, 1.0f);
```

## PWM deadband

O valor `pwm_deadband = 25` e apenas inicial. Ajuste experimentalmente ate o motor comecar a vencer atrito sem dar trancos excessivos.
