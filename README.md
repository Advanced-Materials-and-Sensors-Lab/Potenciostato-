<div align="center">
  <img src="assets/sensa_logo_header.png" alt="SENSA" width="450">

  <h3>Smart Environmental Nanofiber Sensing Architecture</h3>

  [![ESP32](https://img.shields.io/badge/ESP32-embedded-blue?logo=espressif)](https://www.espressif.com/)
  [![Python](https://img.shields.io/badge/Python-3.10+-blue?logo=python)](https://www.python.org/)
  [![Flutter](https://img.shields.io/badge/Flutter-Mobile-02569B?logo=flutter)](https://flutter.dev/)
  [![Machine Learning](https://img.shields.io/badge/Machine%20Learning-Regression-orange)](#aprendizaje-automático)
  [![Status](https://img.shields.io/badge/Estado-Investigación-orange)](#descripción-general)

  **Plataforma integrada para la detección y cuantificación de contaminantes ambientales mediante sensores electroquímicos, instrumentación portátil y aprendizaje automático.**
</div>

---

## Descripción general

**SENSA (Smart Environmental Nanofiber Sensing Architecture)** es una plataforma de investigación que integra electrónica analógica, sistemas embebidos, sensores basados en nanofibras, aplicaciones de adquisición, análisis de datos, y modelos de aprendizaje automático.

El desarrollo se enfoca en la detección y estimación de la concentración de iones cobre (Cu²⁺) en muestras acuosas mediante un potenciostato portátil basado en ESP32 y una celda electroquímica de tres electrodos, con un electrodo de trabajo modificado con nanofibras de poliacrilonitrilo (PAN) y nanopartículas de plata (AgNPs).

El ecosistema comprende:

- Potenciostato SENSA: hardware y firmware para la generación de potenciales y adquisición de señales electroquímicas.
- SENSA Desktop: adquisición, visualización y procesamiento de mediciones.
- SENSA Cells: organización, procesamiento y análisis de datos de celdas electroquímicas.
- SENSA Training: extracción de características, entrenamiento y evaluación de modelos de aprendizaje automático.
- Aplicación móvil SENSA: interfaz portátil desarrollada con Flutter.

## Arquitectura del sistema

```mermaid
flowchart TD
    A["Celda electroquímica<br/>WE: PAN/AgNPs · RE · CE"] <-->|"Potencial y corriente"| B["Potenciostato analógico<br/>TL084 · AD620 · TIA · acondicionamiento"]
    B <-->|"Control y adquisición"| C["ESP32<br/>PWM · ADC"]
    C <-->|"USB Serial"| D["SENSA Desktop<br/>Adquisición y visualización"]
    C <-->|"Bluetooth"| E["Aplicación móvil SENSA"]
    D -->|"Curvas y archivos CSV"| F["SENSA Cells<br/>Organización y procesamiento"]
    F -->|"Dataset y características"| G["SENSA Training<br/>Entrenamiento y validación"]
    G -->|"Modelos exportados"| H["Estimación de Cu²⁺"]
    D -.->|"Datos de nuevos experimentos"| H
```

## Hardware: Potenciostato SENSA

El potenciostato implementa una arquitectura de tres electrodos y un sistema de realimentación analógica que permite controlar el potencial aplicado a la celda y medir la corriente resultante.

### Principales componentes

| Componente | Función |
| --- | --- |
| ESP32 | Control del sistema, generación de señales y adquisición digital |
| TL084 | Etapas de control y acondicionamiento analógico |
| AD620 | Amplificación instrumental de señales |
| TIA | Conversión de corriente electroquímica en voltaje |
| Circuito de acondicionamiento | Filtrado, escalamiento y adaptación de las señales |
| Alimentación analógica ±12 V | Alimentación de las etapas analógicas |

### Firmware

El firmware del ESP32 se encarga de:

- Generar barridos y formas de onda mediante PWM.
- Aplicar los parámetros correspondientes a cada técnica electroquímica.
- Adquirir las señales analógicas mediante el ADC.
- Transmitir los datos al software de adquisición.
- Facilitar la comunicación USB Serial y Bluetooth.
- Coordinar la ejecución de los experimentos.

## Sensor y celda electroquímica

La celda emplea una configuración de tres electrodos:

| Electrodo | Material o configuración |
| --- | --- |
| WE — Electrodo de trabajo | Membrana de nanofibras PAN/AgNPs |
| RE — Electrodo de referencia | Ag/AgCl |
| CE — Contraelectrodo | Grafito |

El estudio emplea soluciones acuosas con concentraciones conocidas de Cu²⁺ y KCl 1 M como electrolito de soporte. La incorporación de nanopartículas de plata en las nanofibras PAN forma parte del diseño y evaluación experimental del sensor.

## Técnicas electroquímicas

| Técnica | Sigla | Propósito |
| --- | --- | --- |
| Voltametría cíclica | CV | Caracterización de la respuesta electroquímica mediante ciclos de potencial |
| Voltametría de barrido lineal | LSV | Obtención de curvas corriente-potencial para el análisis de Cu²⁺ |
| Cronoamperometría | CA | Evaluación de la respuesta de corriente a lo largo del tiempo |

## Protocolo experimental

El protocolo experimental permite obtener señales electroquímicas comparables entre celdas y concentraciones de cobre.

Para cada celda, el registro experimental comprende las siguientes mediciones:

| N.º | Medición | Condición |
| --- | --- | --- |
| 1 | CA | Blanco de KCl |
| 2 | CV | Blanco de KCl |
| 3 | CA | Solución con Cu²⁺ |
| 4 | CV | Solución con Cu²⁺ |
| 5 | LSV 1 | Solución con Cu²⁺ |
| 6 | LSV 2 | Solución con Cu²⁺ |
| 7 | LSV 3 | Solución con Cu²⁺ |

Las mediciones se almacenan para su procesamiento posterior. Según la configuración de análisis, se evalúan las curvas originales y la sustracción de la señal del blanco respecto de las mediciones correspondientes, el promedio de curvas, la extracción de características y la estimación de concentración.

En la etapa de análisis voltamétrico se considera una región de interés de 0.20 a 0.60 V, de acuerdo con la metodología experimental empleada.

## Ecosistema de aplicaciones

### SENSA Desktop

Aplicación de escritorio desarrollada en Python y PyQt para la interacción con el potenciostato.

**Funciones principales:**

- Comunicación con el ESP32 mediante puerto serial.
- Configuración de experimentos CV, LSV y CA.
- Adquisición y visualización de voltaje y corriente en tiempo real.
- Visualización de voltamogramas y cronoamperogramas.
- Exportación de mediciones en archivos CSV.
- Procesamiento y comparación de curvas electroquímicas.
- Herramientas de análisis, historial y cálculo de diluciones.

### SENSA Cells

Herramienta orientada a la gestión y análisis de las mediciones obtenidas con las celdas electroquímicas.

**Funciones principales:**

- Organización de archivos experimentales por celda y concentración.
- Procesamiento de las mediciones conforme al protocolo experimental.
- Visualización y comparación de curvas.
- Preparación de datos para el análisis de Cu²⁺.
- Aplicación de los procedimientos de procesamiento definidos en el estudio.

### SENSA Training

Software orientado al entrenamiento, comparación y evaluación de modelos de regresión para estimar la concentración de Cu²⁺ a partir de señales electroquímicas.

**Funciones principales:**

- Importación de datos experimentales.
- Extracción y selección de características.
- Comparación de señales con y sin sustracción del blanco.
- Configuración de hiperparámetros.
- Entrenamiento y validación cruzada.
- Visualización de valores reales frente a estimados.
- Evaluación de errores y métricas de rendimiento.
- Exportación de modelos en formatos compatibles, como PKL y ONNX.

### Aplicación móvil SENSA

Aplicación desarrollada con Flutter, orientada a facilitar la interacción portátil con el sistema.

**Funciones principales:**

- Conectividad Bluetooth con el ESP32.
- Interfaz de monitoreo portátil.
- Visualización de mediciones electroquímicas.
- Interacción con el sistema durante la ejecución de experimentos.

## Aprendizaje automático

La metodología de aprendizaje automático busca establecer una relación entre las características extraídas de las señales electroquímicas y la concentración de Cu²⁺ en las muestras.

### Flujo de procesamiento

```mermaid
flowchart LR
    A["Datos CSV"] --> B["Preprocesamiento"]
    B --> C["Extracción de características"]
    C --> D["Entrenamiento"]
    D --> E["Validación"]
    E --> F["Estimación de Cu²⁺"]
```

### Modelos evaluados

- Extra Trees Regressor (ETR).
- Random Forest Regressor (RFR).
- Gradient Boosting Regressor (GBR).
- Support Vector Regression (SVR).
- Partial Least Squares Regression (PLSR).
- Multilayer Perceptron (MLP).

### Evaluación

Se consideran las métricas:

- Coeficiente de determinación (R²).
- Error absoluto medio (MAE).
- Raíz del error cuadrático medio (RMSE).
- Error absoluto y porcentual de las estimaciones.

El conjunto experimental incluye concentraciones de 1, 10, 50 y 100 ppm de Cu²⁺. Las señales del blanco intervienen en el procesamiento según la configuración experimental; no se consideran aquí una clase de concentración del modelo de regresión.

Los modelos y técnicas se evalúan bajo condiciones experimentales controladas. El desempeño observado no implica automáticamente la misma exactitud en muestras naturales ni constituye una validación para uso regulatorio.

## Aplicaciones de investigación

- Detección y cuantificación electroquímica de cobre.
- Desarrollo de sensores electroquímicos basados en nanofibras.
- Monitoreo ambiental experimental.
- Investigación de contaminantes en muestras acuosas.
- Instrumentación electroquímica portátil.
- Aprendizaje automático aplicado a señales electroquímicas.
- Investigación académica y enseñanza en laboratorios.

## Organización del proyecto

Los componentes del proyecto se distribuyen en los siguientes módulos funcionales:

| Módulo | Contenido |
| --- | --- |
| Hardware | Esquemáticos, diseño electrónico y PCB |
| Firmware | Código fuente y control del ESP32 |
| SENSA Desktop | Adquisición, visualización y análisis |
| SENSA Cells | Procesamiento de celdas y datos experimentales |
| SENSA Training | Dataset, características, entrenamiento y modelos |
| Flutter App | Aplicación móvil |
| Documentation | Documentación técnica y metodología |
| Assets | Recursos gráficos del proyecto |

## Instalación y puesta en marcha

1. Consultar los esquemáticos y conectar el hardware del potenciostato.
2. Cargar el firmware correspondiente en el ESP32.
3. Configurar el entorno de Python e instalar las dependencias de la aplicación que se utilizará.
4. Ejecutar SENSA Desktop y establecer la comunicación con el dispositivo.
5. Configurar y realizar un experimento electroquímico.
6. Guardar los archivos de medición en formato CSV.
7. Procesar las mediciones en SENSA Cells y, cuando corresponda, utilizar SENSA Training para el análisis y la estimación.
8. Opcionalmente, configurar la aplicación Flutter y establecer la comunicación Bluetooth.

Los requisitos específicos de instalación y las instrucciones de cada módulo dependen de su versión.

## Estado del proyecto

SENSA se encuentra orientado a la investigación y validación experimental de un sistema integrado de detección electroquímica y cuantificación de Cu²⁺.

El trabajo reúne el diseño y construcción del potenciostato, la evaluación del sensor, la adquisición de señales, el desarrollo de aplicaciones de software y la evaluación de técnicas de aprendizaje automático.

## Citación

Si utilizas este proyecto en una investigación, puedes citar el repositorio de la siguiente manera:

```bibtex
@misc{torres2026sensa,
  author = {Torres, Evelin},
  title = {SENSA: Smart Environmental Nanofiber Sensing Architecture},
  year = {2026},
  howpublished = {GitHub repository},
  url = {https://github.com/Advanced-Materials-and-Sensors-Lab/Potenciostato-}
}
```

## Licencia y uso

Consulta el archivo [LICENSE](LICENSE), si está disponible en el repositorio, para conocer las condiciones de uso y distribución del código y los demás recursos del proyecto.

## Autores

**Evelin Torres**

Desarrollo de una plataforma de instrumentación electroquímica que integra electrónica analógica, sistemas embebidos, sensores basados en nanofibras, aplicaciones de escritorio y móviles, procesamiento de señales y aprendizaje automático.

---

<div align="center">
  <strong>SENSA</strong><br>
  Smart Environmental Nanofiber Sensing Architecture
</div>
