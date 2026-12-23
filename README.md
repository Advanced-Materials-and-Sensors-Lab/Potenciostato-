<div align="center">
  <img src="assets/sensa_logo_header.png" alt="SENSA" width="450">

  <h3>Smart Environmental Nanofiber Sensing Architecture</h3>

  [![ESP32](https://img.shields.io/badge/ESP32-embedded-blue?logo=espressif)](https://www.espressif.com/)
  [![Python](https://img.shields.io/badge/Python-3.10+-blue?logo=python)](https://www.python.org/)
  [![Flutter](https://img.shields.io/badge/Flutter-Mobile-02569B?logo=flutter)](https://flutter.dev/)
  [![Machine Learning](https://img.shields.io/badge/Machine%20Learning-Regression-orange)](#machine-learning)
  [![Status](https://img.shields.io/badge/Status-Research-orange)](#overview)

  **Integrated platform for the detection and quantification of environmental contaminants using electrochemical sensors, portable instrumentation, and machine learning.**

</div>

---

## Overview

**SENSA (Smart Environmental Nanofiber Sensing Architecture)** is a research platform that integrates analog electronics, embedded systems, nanofiber-based sensors, data acquisition and analysis applications, and machine learning models.

The portable potentiostat is powered by a rechargeable battery and communicates with the applications exclusively through Bluetooth Low Energy (BLE). The USB port is used solely for battery charging.

The project focuses on the detection and estimation of copper ion (Cu²⁺) concentrations in aqueous samples using an ESP32-based portable potentiostat and a three-electrode electrochemical cell, with a working electrode modified with polyacrylonitrile (PAN) nanofibers and silver nanoparticles (AgNPs).

The SENSA ecosystem includes:

- SENSA Potentiostat: hardware and firmware for potential generation and electrochemical signal acquisition.
- SENSA Desktop: measurement acquisition, visualization, and processing.
- SENSA Cells: organization, processing, and analysis of electrochemical cell data.
- SENSA Training: feature extraction, machine learning model training, and evaluation.
- SENSA Mobile App: a portable interface developed with Flutter.

## System Architecture

```mermaid
flowchart TD
    A["Electrochemical cell<br/>WE: PAN/AgNPs · RE · CE"] <-->|"Potential and current"| B["Analog potentiostat<br/>TL084 · TIA · signal conditioning"]
    B <-->|"Control and acquisition"| C["ESP32<br/>PWM · ADC"]
    C <-->|"BLE"| D["SENSA Desktop<br/>Acquisition and visualization"]
    C <-->|"BLE"| E["SENSA Mobile App"]
    D -->|"Curves and CSV files"| F["SENSA Cells<br/>Data organization and processing"]
    F -->|"Dataset and features"| G["SENSA Training<br/>Training and validation"]
    G -->|"Exported models"| H["Cu²⁺ concentration estimation"]
    D -.->|"New experimental data"| H
    U["USB port<br/>Charging only"] -->|"Battery charging"| V["Rechargeable battery"]
    V -->|"Power supply"| C
    V -->|"Power supply"| B
```

## Hardware: SENSA Potentiostat

The potentiostat implements a three-electrode architecture with an analog feedback control system to regulate the potential applied to the electrochemical cell and measure the resulting current.

### Main Components

| Component | Function |
| --- | --- |
| ESP32 | System control, signal generation, and digital acquisition |
| TL084 | Analog control and signal conditioning stages |
| TIA (Transimpedance Amplifier) | Conversion of electrochemical current into voltage |
| Signal conditioning circuit | Signal filtering, scaling, and conditioning |
| ±12 V analog power supply | Power supply for the analog stages |
| Rechargeable battery | Portable power supply for the system |
| USB port | Battery charging only; no data transfer |

### Firmware

The ESP32 firmware is responsible for:

- Generating potential sweeps and waveforms using PWM.
- Applying the parameters corresponding to each electrochemical technique.
- Acquiring analog signals through the ADC.
- Transmitting data to the acquisition software.
- Establishing wireless Bluetooth Low Energy (BLE) communication to exchange measurements and control parameters.
- Coordinating experimental procedures.

## Sensor and Electrochemical Cell

The electrochemical cell uses a three-electrode configuration:

| Electrode | Material or configuration |
| --- | --- |
| WE — Working Electrode | PAN/AgNPs nanofiber membrane |
| RE — Reference Electrode | Ag/AgCl |
| CE — Counter Electrode | Graphite |

The study uses aqueous solutions with known Cu²⁺ concentrations and 1 M KCl as the supporting electrolyte. The incorporation of silver nanoparticles into PAN nanofibers is part of the sensor design and experimental evaluation.

## Electrochemical Techniques

| Technique | Abbreviation | Purpose |
| --- | --- | --- |
| Cyclic Voltammetry | CV | Characterization of the electrochemical response through potential cycles |
| Linear Sweep Voltammetry | LSV | Acquisition of current–potential curves for Cu²⁺ analysis |
| Chronoamperometry | CA | Evaluation of the current response over time |

## Experimental Protocol

The experimental protocol provides comparable electrochemical signals across different cells and copper concentrations.

The experimental record for each cell comprises seven measurements:

| No. | Measurement | Condition |
| --- | --- | --- |
| 1 | CA | KCl blank |
| 2 | CV | KCl blank |
| 3 | CA | Cu²⁺ solution |
| 4 | CV | Cu²⁺ solution |
| 5 | LSV 1 | Cu²⁺ solution |
| 6 | LSV 2 | Cu²⁺ solution |
| 7 | LSV 3 | Cu²⁺ solution |

Measurements are stored for subsequent processing. Depending on the analysis configuration, the workflow evaluates the original curves and blank-subtracted signals, curve averaging, feature extraction, and concentration estimation.

A potential region of interest (ROI) from 0.20 to 0.60 V is considered during voltammetric analysis, according to the experimental methodology.

## Software Ecosystem

### SENSA Desktop

A desktop application developed using Python and PyQt to interact with the potentiostat.

**Main Features:**

- Wireless communication with the ESP32 exclusively through Bluetooth Low Energy (BLE).
- Configuration of CV, LSV, and CA experiments.
- Real-time voltage and current acquisition and visualization.
- Visualization of voltammograms and chronoamperograms.
- Export of measurements to CSV files.
- Processing and comparison of electrochemical curves.
- Analysis tools, measurement history, and dilution calculations.

### SENSA Cells

A tool designed to manage and analyze measurements acquired from electrochemical cells.

**Main Features:**

- Organization of experimental files by cell and concentration.
- Measurement processing according to the experimental protocol.
- Curve visualization and comparison.
- Data preparation for Cu²⁺ analysis.
- Implementation of the processing procedures defined in the study.

### SENSA Training

Software designed to train, compare, and evaluate regression models for estimating Cu²⁺ concentration from electrochemical signals.

**Main Features:**

- Experimental data import.
- Feature extraction and selection.
- Comparison of signals with and without blank subtraction.
- Hyperparameter configuration.
- Model training and cross-validation.
- Visualization of actual versus predicted concentrations.
- Error analysis and performance evaluation.
- Model export in compatible formats, including PKL and ONNX.

### SENSA Mobile App

A Flutter-based mobile application designed to provide portable interaction with the system.

**Main Features:**

- Bluetooth Low Energy (BLE) connectivity with the ESP32.
- Portable monitoring interface.
- Visualization of electrochemical measurements.
- Interaction with the system during experimental procedures.

## Machine Learning

The machine learning methodology establishes a relationship between features extracted from electrochemical signals and the Cu²⁺ concentration in the samples.

### Data Processing Workflow

```mermaid
flowchart LR
    A["CSV data"] --> B["Preprocessing"]
    B --> C["Feature extraction"]
    C --> D["Model training"]
    D --> E["Validation"]
    E --> F["Cu²⁺ concentration estimation"]
```

### Evaluated Models

- Extra Trees Regressor (ETR).
- Random Forest Regressor (RFR).
- Gradient Boosting Regressor (GBR).
- Support Vector Regression (SVR).
- Partial Least Squares Regression (PLSR).
- Multilayer Perceptron (MLP).

### Performance Evaluation

The following evaluation metrics are considered:

- Coefficient of determination (R²).
- Mean Absolute Error (MAE).
- Root Mean Square Error (RMSE).
- Absolute and percentage estimation errors.

The experimental dataset includes Cu²⁺ concentrations of 1, 10, 50, and 100 ppm. Blank signals are used for preprocessing according to the experimental configuration and are not included as an additional target concentration in the regression dataset.

The models and techniques are evaluated under controlled experimental conditions. The observed performance does not automatically imply equivalent accuracy in natural samples or establish validation for regulatory use.

## Research Applications

- Electrochemical detection and quantification of copper.
- Development of nanofiber-based electrochemical sensors.
- Experimental environmental monitoring.
- Investigation of contaminants in aqueous samples.
- Portable electrochemical instrumentation.
- Machine learning applied to electrochemical signals.
- Academic research and laboratory education.

## Project Organization

The project consists of the following functional modules:

| Module | Contents |
| --- | --- |
| Hardware | Schematics, electronic design, and PCB |
| Firmware | ESP32 source code and device control |
| SENSA Desktop | Data acquisition, visualization, and analysis |
| SENSA Cells | Electrochemical cell data and experimental data processing |
| SENSA Training | Dataset, features, training, and models |
| Flutter App | Mobile application |
| Documentation | Technical documentation and methodology |
| Assets | Project graphic resources |

## Installation and Getting Started

1. Review the schematics and connect the potentiostat hardware.
2. Upload the corresponding firmware to the ESP32.
3. Configure the Python environment and install the dependencies required by the selected application.
4. Launch SENSA Desktop and establish a BLE connection with the device.
5. Configure and perform an electrochemical experiment.
6. Save the measurement files in CSV format.
7. Process the measurements in SENSA Cells and, when applicable, use SENSA Training for analysis and concentration estimation.
8. Optionally, configure the Flutter mobile application and establish a BLE connection.

The USB port is used exclusively for battery charging. It is not used for communication or measurement data transfer during system operation.

Specific installation requirements and instructions for each module depend on its version.

## Project Status

SENSA is designed for research and experimental validation of an integrated system for electrochemical detection and quantification of Cu²⁺.

The project brings together potentiostat design and construction, sensor evaluation, signal acquisition, software application development, and the evaluation of machine learning techniques.

## Citation

If you use this project in your research, please cite the repository as follows:

```bibtex
@misc{torres2026sensa,
  author = {Torres, Evelin},
  title = {SENSA: Smart Environmental Nanofiber Sensing Architecture},
  year = {2026},
  howpublished = {GitHub repository},
  url = {https://github.com/Advanced-Materials-and-Sensors-Lab/Potenciostato-}
}
```

## License and Usage

Refer to the repository's [LICENSE](LICENSE) file, if available, for the terms governing the use and distribution of the source code and other project resources.

## Author

**Evelin Torres**

Development of an electrochemical instrumentation platform integrating analog electronics, embedded systems, nanofiber-based sensors, desktop and mobile applications, signal processing, and machine learning.

---

<div align="center">
  <strong>SENSA</strong><br>
  Smart Environmental Nanofiber Sensing Architecture
</div>
