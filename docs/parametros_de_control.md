# Parámetros de control del SADI

Este documento explica qué es cada elemento del sistema de control de la incubadora (variable controlada, variable de mando, variable manipulada, perturbaciones, etc.) y dónde aparece en el firmware [`esp32-s3/src/main_Sistema.cpp`](../esp32-s3/src/main_Sistema.cpp).

El SADI tiene **dos lazos de control independientes**:

1. **Temperatura:** lazo cerrado con controlador **PID + feed-forward**, actuando sobre un foco halógeno.
2. **Humedad:** lazo cerrado con controlador **on/off con histéresis**, actuando sobre un humidificador ultrasónico.

---

## 1. Conceptos básicos

Antes de ver cada lazo, conviene tener claros los términos. Un lazo de control cerrado siempre tiene la misma estructura:

```mermaid
flowchart LR
    SP([Setpoint]) --> S((Σ))
    S -- "error e" --> C[Controlador]
    C -- "señal de control u<br/>(variable de mando)" --> A[Actuador]
    A -- "variable manipulada" --> P[Planta / proceso]
    D([Perturbaciones]) --> P
    P -- "variable controlada" --> M[Sensor]
    M -- "medición (realimentación)" --> S
```

| Término | Qué es | Pregunta que responde |
|---|---|---|
| **Variable controlada** (PV, *process variable*) | La magnitud física que queremos mantener en un valor | ¿Qué quiero controlar? |
| **Setpoint / referencia** (SP) | El valor deseado de la variable controlada | ¿A qué valor la quiero? |
| **Error** (e) | Diferencia entre lo deseado y lo medido: e = SP − PV | ¿Cuánto me falta? |
| **Controlador** | El algoritmo que decide qué hacer a partir del error | ¿Cómo decido? |
| **Señal de control / variable de mando** (u) | La salida del controlador: una orden, normalmente eléctrica | ¿Qué orden doy? |
| **Actuador / elemento final de control** | El dispositivo que convierte la orden en una acción física | ¿Quién ejecuta la orden? |
| **Variable manipulada** | La magnitud física que el actuador cambia en el proceso para afectar a la variable controlada | ¿Qué cambio en el proceso? |
| **Planta / proceso** | El sistema físico que se controla | ¿Sobre qué actúo? |
| **Sensor / transmisor** | Mide la variable controlada y la devuelve al controlador | ¿Cómo me entero del resultado? |
| **Perturbación** | Cualquier entrada que afecta a la variable controlada y que el controlador **no** decide | ¿Qué me desvía sin que yo lo quiera? |

> **Nota sobre los nombres:** en algunos libros *variable de mando* y *variable manipulada* son sinónimos. En este documento se separan: la **variable de mando** es la orden que sale del controlador (un número, un PWM, un ON/OFF) y la **variable manipulada** es la magnitud física que cambia en el proceso (calor, vapor de agua). Si la asignatura sigue un libro concreto, conviene usar su nomenclatura.

---

## 2. Lazo de temperatura (PID + feed-forward)

```mermaid
flowchart LR
    SP(["Setpoint<br/>37.5 °C"]) --> S((Σ))
    S -- "e = SP − T_inc" --> PID["PID<br/>(Kp, Ti, Ts = 2 s)"]
    TA(["T ambiente<br/>(DHT22 ambiental)"]) --> FF["Feed-forward"]
    PID -- "u_pid" --> SUM((+))
    FF -- "u_ff" --> SUM
    SUM -- "u (0…1) → PWM 0…255" --> BTS["BTS7960"]
    BTS -- "potencia eléctrica" --> FOCO["Foco halógeno"]
    FOCO -- "calor" --> INC["Cámara de la incubadora"]
    PERT(["Puerta, huevos,<br/>humidificador, ventilador"]) --> INC
    TA -.-> INC
    INC -- "T_inc" --> DHT["DHT22 sistema"]
    DHT --> S
```

| Concepto | En este proyecto | En el código |
|---|---|---|
| **Variable controlada** | Temperatura del aire dentro de la incubadora | `Point_Value_Temperatura_Incubadora` |
| **Setpoint** | 37,5 °C, ajustable desde la web | `Setpoint` |
| **Error** | e = SP − T_inc, en °C | `err` en el Scope |
| **Controlador** | PID incremental (forma de velocidad) con anti-windup, más feed-forward | `Calculo_PID`, `FeedForward` |
| **Variable de mando** | u, normalizada entre 0 y 1, que se convierte en PWM de 0 a 255 a 15 kHz | `PID_Temperatura.u` ("Salida PID" en el Scope) |
| **Actuador** | Driver BTS7960 + foco halógeno de 12 V | `Controlar_Calentador_BTS7960` |
| **Variable manipulada** | Potencia eléctrica convertida en calor por el foco | `PWM_Calentador_Actual` ("Foco" en el Scope y el registro) |
| **Planta** | Cámara de la incubadora: el aire, las paredes y lo que haya dentro | modelo en las constantes `K_Temperatura`, `Tiempo_de_*` |
| **Sensor** | DHT22 del sistema, dentro de la cámara | `dht1` |
| **Perturbación medida** | Temperatura ambiente, compensada con el feed-forward | `Point_Value_Temperatura_Ambiental` (`dht2`) |
| **Perturbaciones no medidas** | Abrir la puerta, calor de los huevos, niebla del humidificador (enfría), flujo del ventilador | — |

### 2.1 Modelo de la planta

La temperatura de la cámara se modeló como un sistema de **primer orden con retardo** (FOPDT), a partir de una prueba en lazo abierto:

$$
G(s) = \frac{K \, e^{-\theta s}}{\tau s + 1}
$$

| Parámetro | Valor | Significado | Constante en el código |
|---|---|---|---|
| K | 68,5 °C | Cuánto subiría la temperatura sobre el ambiente con el foco al 100 % en régimen permanente | `K_Temperatura` |
| τ | 172 s | Constante de tiempo: lo lento que responde la cámara | `Tiempo_de_Subida_Sistema_Temperatura` |
| θ | 4 s | Retardo puro del sistema | `Tiempo_de_Retardo_Sistema_Temperatura` |
| τ sensor | 26,38 s | El DHT22 tarda en seguir los cambios reales del aire | `Tiempo_de_Subida_Sensor_Temperatura` |
| θ sensor | 4,2 s | Retardo del sensor | `Tiempo_de_Retardo_Sensor_Temperatura` |

En la práctica: si el foco estuviera al 100 % de forma continua, la cámara se calentaría unos 68,5 °C por encima del ambiente. Por eso el foco casi nunca necesita ir al máximo para mantener 37,5 °C. Hace falta muy poca potencia.

### 2.2 Controlador PID

Se usa la **forma de velocidad (incremental)**, que en cada muestreo calcula cuánto *cambia* la salida en lugar de su valor absoluto:

$$
u_{pid}[k] = u_{pid}[k-1] + (K_p + K_i + K_d)\,e[k] - (K_p + 2K_d)\,e[k-1] + K_d\,e[k-2]
$$

con las ganancias discretas:

$$
K_i = \frac{K_p \, T_s}{T_i} \qquad K_d = \frac{K_p \, T_d}{T_s}
$$

| Parámetro | Valor por defecto | Significado |
|---|---|---|
| T_s | 2 s | Periodo de muestreo (`Tiempo_de_Muestreo`). Es el mismo periodo de lectura del DHT22. |
| K_p | ≈ 0,074 (1/°C) | Ganancia proporcional. Por cada 1 °C de error, la salida cambia un 7,4 %. |
| T_i | 172 s | Tiempo integral. Se toma igual a τ de la planta. |
| T_d | 0 | Sin acción derivativa. Con el ruido del DHT22 empeoraría el control. |

El K_p por defecto sale de la regla de sintonía `Kp_Sintonia`:

$$
K_p = \frac{0{,}6\,\tau}{2\,K\,(\theta_{sensor} + \theta + T_s)} = \frac{0{,}6 \cdot 172}{2 \cdot 68{,}5 \cdot (4{,}2 + 4 + 2)} \approx 0{,}074
$$

K_p y T_i se pueden cambiar desde la web y se guardan en la memoria flash.

**Por qué la forma de velocidad:**
- Se pueden cambiar K_p y T_i en marcha sin que la salida pegue un salto.
- El **anti-windup** es sencillo: basta con saturar u_pid para que la salida total quede entre 0 y 1. Así la parte integral no se acumula mientras el foco está al 100 % o al 0 %.

### 2.3 Feed-forward

El feed-forward se adelanta a la perturbación más importante: **la temperatura ambiente**. Cuanto más frío está el ambiente, más potencia hace falta para mantener el setpoint, y el feed-forward la aporta sin esperar a que aparezca un error.

$$
u_{ff} = 0{,}3 \cdot \frac{SP - T_{amb}}{K}
$$

Ejemplo: con SP = 37,5 °C y T_amb = 25 °C, u_ff = 0,3 · 12,5 / 68,5 ≈ 0,055, es decir un **5,5 %** de potencia base. El PID solo corrige lo que falte.

El factor 0,3 hace que el feed-forward solo aporte un 30 % de la estimación del modelo. Es una decisión conservadora: si el modelo no es exacto, el PID compensa la diferencia sin que el feed-forward provoque sobrecalentamiento.

Si falla el sensor ambiental, u_ff = 0 y el lazo sigue funcionando solo con el PID (estado `FALLA_AMB` en el registro).

La salida final es:

$$
u = u_{pid} + u_{ff} \qquad (0 \le u \le 1) \qquad \text{PWM} = u \cdot 255
$$

---

## 3. Lazo de humedad (on/off con histéresis)

```mermaid
flowchart LR
    SP(["Setpoint<br/>60 % HR ± 3 %"]) --> C["On/off con histéresis<br/>(mín. 10 s entre cambios)"]
    C -- "ON / OFF" --> R["Relé"]
    R -- "12 V" --> H["Humidificador<br/>ultrasónico"]
    H -- "vapor de agua" --> INC["Cámara de la incubadora"]
    PERT(["Puerta, humedad ambiente,<br/>temperatura, ventilador"]) --> INC
    INC -- "HR_inc" --> DHT["DHT22 sistema"]
    DHT --> C
```

| Concepto | En este proyecto | En el código |
|---|---|---|
| **Variable controlada** | Humedad relativa del aire dentro de la incubadora | `Point_Value_Humedad_Incubadora` |
| **Setpoint** | 60 % HR, ajustable desde la web | `Setpoint_Humedad` |
| **Histéresis** | ±3 % HR, ajustable | `Histeresis_Humedad` |
| **Controlador** | On/off con histéresis y tiempo mínimo entre conmutaciones | `Control_OnOff_Humedad` |
| **Variable de mando** | ON / OFF, una señal discreta en el GPIO 15 | `Rele_Humedad_Encendido` ("Relé humedad" en el Scope) |
| **Actuador** | Módulo de relé + humidificador ultrasónico de 12 V | `Escribir_Rele_Humedad` |
| **Variable manipulada** | Vapor de agua (niebla) que entra en la cámara | — |
| **Planta** | El aire de la cámara | — |
| **Sensor** | El mismo DHT22 del sistema | `dht1` |
| **Perturbaciones** | Abrir la puerta, humedad ambiente, cambios de temperatura y el ventilador | — |

### 3.1 Cómo funciona

Con los valores por defecto (SP = 60 %, histéresis = 3 %):

- Si HR ≤ **57 %**, el humidificador **se enciende**.
- Si HR ≥ **63 %**, el humidificador **se apaga**.
- Entre 57 % y 63 % mantiene el estado anterior. Esa banda muerta es la **histéresis**, y evita que el relé conmute sin parar cuando la humedad está cerca del setpoint.
- Además, el relé no cambia de estado si no han pasado al menos **10 s** desde el último cambio (`Tiempo_Minimo_Rele_ms`). Así se protegen los contactos del relé.

### 3.2 Por qué on/off y no PID

- El humidificador ultrasónico tiene su propio oscilador interno y no admite PWM rápido. Con el puente H se activaba a pulsos aunque el PWM estuviera al máximo.
- La humedad es un proceso lento, así que un on/off con histéresis la mantiene dentro de ±2–3 % sin problemas, que es suficiente para incubación.
- Lo normal es que la humedad suba un poco por encima de 63 % después de apagar, porque la niebla que ya salió se sigue mezclando con el aire unos segundos. Si se pasa demasiado, se puede reducir la histéresis o alejar el humidificador del sensor.

Si en el futuro se necesita más precisión, se puede usar un **PID con PWM lento** (ventana de tiempo de 10–20 s) con un MOSFET en lugar del relé.

---

## 4. Elementos que no son variables de control

| Elemento | Papel en el sistema |
|---|---|
| **Ventilador** | Siempre encendido (GPIO 6 y 7 en alto). Mezcla el aire para que la temperatura y la humedad sean uniformes en la cámara. Desde el punto de vista del control es parte de la planta, no un actuador. |
| **DHT22 ambiental** | No cierra ningún lazo. Solo mide la perturbación (temperatura ambiente) para el feed-forward. |
| **Corte por sobretemperatura** | Si T_inc ≥ 40 °C (`Temperatura_Maxima_Seguridad`), fuerza u = 0 y apaga el foco. Es una protección y está fuera del lazo de control. En el registro aparece como `SOBRETEMP`. |
| **Falla del sensor** | Si el DHT22 del sistema no da lecturas válidas durante 10 s, se apagan el foco y el humidificador y el PID se reinicia. Sin medición no se puede controlar. En el registro aparece como `FALLA_INC` o `AMBOS`. |

---

## 5. Acoplamiento entre los dos lazos

Los dos lazos no son realmente independientes. Cada uno afecta a la variable del otro:

- **Calentar baja la humedad relativa.** El aire caliente admite más vapor de agua, así que con la misma cantidad de agua la HR baja. Cuando el foco calienta, el lazo de humedad ve una perturbación.
- **La niebla enfría.** Las gotas del humidificador absorben calor al evaporarse. Cuando el humidificador se enciende, el lazo de temperatura ve una perturbación.

El SADI trata el sistema como **dos lazos SISO** (una entrada y una salida cada uno), y cada controlador ve el efecto del otro como una perturbación no medida que corrige por realimentación. Como la humedad tiene una banda ancha (±3 %) y la temperatura cambia lentamente (τ = 172 s), este enfoque es suficiente. Un control MIMO (multivariable) sería más preciso, pero mucho más complejo de diseñar.

---

## 6. Dónde ver cada variable

| Variable | Scope (tiempo real) | Registro (CSV) |
|---|---|---|
| Temperatura incubadora | Temperatura | `t_inc` |
| Humedad incubadora | Humedad | `h_inc` |
| Temperatura ambiente | — | `t_amb` |
| Setpoint temperatura | Setpoint T | `sp_t` |
| Setpoint humedad | Setpoint HR | — |
| Error de temperatura | Error T | — |
| Señal de control del PID (u) | Salida PID T | `u_pid_pct` |
| Potencia real del foco | Foco halógeno | `foco_pct` |
| Estado del humidificador | Relé humedad | `rele` |
| Estado de los sensores y la seguridad | — | `estado` |

**Salida PID** es la variable de mando (la orden del controlador) y **Foco** es lo que realmente se aplica al actuador. Con el firmware actual coinciden siempre: cuando salta una protección (sobretemperatura o falla del sensor), el código también pone u = 0, así que los dos marcan 0. La columna del foco sirve para confirmar qué llega de verdad al BTS7960, por ejemplo si en el futuro se añade otra protección o un modo manual que no pase por el PID.
