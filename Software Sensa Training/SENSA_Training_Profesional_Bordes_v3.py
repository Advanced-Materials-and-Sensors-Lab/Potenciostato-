# =========================================================
# SENSA TRAINING v3.0
# Entrenamiento de modelos para estimacion de Cu2+
# Unidad experimental: CELDA COMPLETA
# Protocolo esperado:
#   1) CA blanco
#   2) CV blanco
#   3) CA adicion Cu
#   4) CV adicion Cu
#   5) LSV 1
#   6) LSV 2
#   7) LSV 3
# =========================================================

import sys
import os
import re
import glob
import json
import tempfile
import subprocess
from collections import OrderedDict

import joblib
import numpy as np
import pandas as pd

from PyQt5 import QtWidgets, QtCore
from PyQt5.QtGui import QFont, QPixmap

import matplotlib
matplotlib.use("Qt5Agg")
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

from sklearn.base import clone
from sklearn.cross_decomposition import PLSRegression
from sklearn.svm import SVR
from sklearn.neural_network import MLPRegressor
from sklearn.ensemble import (
    RandomForestRegressor,
    ExtraTreesRegressor,
    GradientBoostingRegressor,
)
from sklearn.pipeline import Pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.model_selection import KFold, StratifiedKFold, cross_val_predict
from sklearn.metrics import mean_absolute_error, mean_squared_error, r2_score


# =========================================================
# CONFIGURACION GENERAL
# =========================================================

APP_NAME = "SENSA TRAINING"
APP_VERSION = "5.0 - Protocolo completo + normalización por referencia"
ROI_MIN_V = 0.20
ROI_MAX_V = 0.60
EPS = 1e-9

# Formato antiguo
OLD_REQUIRED_COLUMNS = [
    "Tiempo_s",
    "Voltaje_V",
    "Corriente_uA",
    "Tipo",
    "Concentracion_ppm",
]

# Formato nuevo
NEW_REQUIRED_COLUMNS = [
    "Tiempo_ms",
    "Modo",
]

VOLTAGE_CANDIDATES = [
    "Vset",
    "Vset_V",
    "Vce_calc",
]

TARGET_CANDIDATES = [
    "Concentracion_Cu_ppm",
    "Concentracion_ppm",
    "Concentracion_Cu_ppb",
]

PROTOCOL_KEYS = [
    "CA_BLANK",
    "CV_BLANK",
    "CA_CU",
    "CV_CU",
    "LSV_1",
    "LSV_2",
    "LSV_3",
]

PROTOCOL_LABELS = OrderedDict([
    ("CA_BLANK", "CA blanco"),
    ("CV_BLANK", "CV blanco"),
    ("CA_CU", "CA Cu"),
    ("CV_CU", "CV Cu"),
    ("LSV_1", "LSV 1"),
    ("LSV_2", "LSV 2"),
    ("LSV_3", "LSV 3"),
])

MODEL_NAMES = [
    "PLS Regression",
    "SVR",
    "Random Forest Regressor",
    "Extra Trees Regressor",
    "Gradient Boosting Regressor",
    "MLP Regressor",
]

# Subconjunto fijo de variables para ML. El dataset maestro conserva muchas más
# características, pero los modelos reciben el mismo conjunto compacto y
# electroquímicamente interpretable para reducir sobreajuste con datasets pequeños.
ML_FEATURE_CANDIDATES = [
    # CA: estado basal, estado tras Cu y cambio blanco -> Cu
    "CA_BLANK_I_mean_uA",
    "CA_BLANK_I_final_uA",
    "CA_BLANK_Slope_uA_s",
    "CA_BLANK_Noise_uA",
    "CA_CU_I_mean_uA",
    "CA_CU_I_final_uA",
    "CA_CU_Slope_uA_s",
    "CA_CU_Noise_uA",
    "CA_DELTA_I_mean_uA",
    "CA_DELTA_I_final_uA",
    "CA_DELTA_Slope_uA_s",

    # CV: primer barrido ascendente, ROI 0.20-0.60 V
    "CV_BLANK_Peak_corrected_uA",
    "CV_BLANK_V_peak_corrected_V",
    "CV_BLANK_Area_corrected_uA_V",
    "CV_CU_Peak_corrected_uA",
    "CV_CU_V_peak_corrected_V",
    "CV_CU_Area_corrected_uA_V",
    "CV_CU_SNR",
    "CV_Delta_I_peak_uA",
    "CV_Delta_V_peak_V",
    "CV_Delta_I_mean_uA",
    "CV_Delta_Area_uA_V",

    # LSV: las 3 repeticiones entran mediante promedio y reproducibilidad
    "LSV_mean_Peak_corrected_uA",
    "LSV_mean_V_peak_corrected_V",
    "LSV_mean_Area_corrected_uA_V",
    "LSV_mean_SNR",
    "LSV_std_Peak_corrected_uA",
    "LSV_std_V_peak_corrected_V",
    "LSV_std_Area_corrected_uA_V",
    "LSV_cv_Peak_corrected_uA",
]


# =========================================================
# CANVAS MATPLOTLIB
# =========================================================

class MplCanvas(FigureCanvas):
    def __init__(self, title="", xlabel="", ylabel=""):
        self.fig = Figure(figsize=(5, 4), dpi=100, facecolor="#FFFFFF")
        self.ax = self.fig.add_subplot(111)
        super().__init__(self.fig)
        self.title = title
        self.xlabel = xlabel
        self.ylabel = ylabel
        self.apply_theme()

    def apply_theme(self):
        self.ax.set_facecolor("#FFFFFF")
        self.ax.set_title(self.title, fontsize=11, fontweight="bold", color="#0F172A", pad=12)
        self.ax.set_xlabel(self.xlabel, fontsize=9, color="#334155")
        self.ax.set_ylabel(self.ylabel, fontsize=9, color="#334155")
        self.ax.grid(True, color="#CBD5E1", linewidth=0.7, alpha=0.65, linestyle="--")
        self.ax.tick_params(colors="#475569", labelsize=8)
        for spine in self.ax.spines.values():
            spine.set_color("#94A3B8")
            spine.set_linewidth(0.9)
        self.fig.tight_layout(pad=2.0)

    def clear_plot(self):
        self.ax.clear()
        self.apply_theme()
        self.draw()


# =========================================================
# HMI PRINCIPAL
# =========================================================

class TrainingHMI(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.files = []
        self.cells = []
        self.unassigned_files = []
        self.feature_df = None

        self.model = None
        self.model_name = None
        self.metrics = None
        self.feature_columns = None
        self.model_results = None
        self.best_model_name = None

        # Normalización electroquímica por celda de referencia.
        # Cada uno de los 7 archivos se normaliza contra su homólogo de la referencia.
        self.normalization_enabled = False
        self.reference_cell_id = None
        self.normalization_factors = {}

        self.build_ui()

    # =====================================================
    # INTERFAZ
    # =====================================================

    def build_ui(self):
        self.setWindowTitle(APP_NAME)
        self.resize(1640, 920)
        self.setMinimumSize(1200, 760)

        central = QtWidgets.QWidget()
        central.setObjectName("centralWidget")
        self.setCentralWidget(central)

        root = QtWidgets.QHBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # ---------------- SIDEBAR ----------------
        sidebar = QtWidgets.QFrame()
        sidebar.setObjectName("sidebar")
        sidebar.setFixedWidth(230)
        side = QtWidgets.QVBoxLayout(sidebar)
        side.setContentsMargins(18, 22, 18, 20)
        side.setSpacing(10)

        brand_icon = QtWidgets.QLabel("⌁")
        brand_icon.setObjectName("brandIcon")
        brand_icon.setAlignment(QtCore.Qt.AlignCenter)

        brand_title = QtWidgets.QLabel("SENSA")
        brand_title.setObjectName("brandTitle")
        brand_title.setAlignment(QtCore.Qt.AlignCenter)

        brand_subtitle = QtWidgets.QLabel("TRAINING")
        brand_subtitle.setObjectName("brandSubtitle")
        brand_subtitle.setAlignment(QtCore.Qt.AlignCenter)

        brand_desc = QtWidgets.QLabel("Entrenamiento ML\npor protocolo electroquímico completo")
        brand_desc.setObjectName("brandDescription")
        brand_desc.setAlignment(QtCore.Qt.AlignCenter)
        brand_desc.setWordWrap(True)

        side.addWidget(brand_icon)
        side.addWidget(brand_title)
        side.addWidget(brand_subtitle)
        side.addWidget(brand_desc)
        side.addSpacing(16)

        nav_items = [
            ("⌂", "Inicio"),
            ("▣", "Celdas"),
            ("✓", "Protocolo"),
            ("✦", "Características"),
            ("◉", "Modelos"),
            ("◔", "Resultados"),
            ("⇧", "Exportación"),
        ]

        self.nav_buttons = []
        for i, (icon, text) in enumerate(nav_items):
            btn = QtWidgets.QPushButton(f"{icon}   {text}")
            btn.setObjectName("navActive" if i == 0 else "navButton")
            btn.setCursor(QtCore.Qt.PointingHandCursor)
            btn.setMinimumHeight(40)
            self.nav_buttons.append(btn)
            side.addWidget(btn)

        side.addStretch()

        thesis_box = QtWidgets.QFrame()
        thesis_box.setObjectName("thesisBox")
        thesis_layout = QtWidgets.QVBoxLayout(thesis_box)
        thesis_layout.setContentsMargins(12, 14, 12, 14)
        flask = QtWidgets.QLabel("⚗")
        flask.setAlignment(QtCore.Qt.AlignCenter)
        flask.setObjectName("flaskIcon")
        cu = QtWidgets.QLabel("Cu²⁺")
        cu.setAlignment(QtCore.Qt.AlignCenter)
        cu.setObjectName("cuLabel")
        thesis = QtWidgets.QLabel("Proyecto de Tesis\n2026")
        thesis.setAlignment(QtCore.Qt.AlignCenter)
        thesis.setObjectName("thesisLabel")
        thesis_layout.addWidget(flask)
        thesis_layout.addWidget(cu)
        thesis_layout.addWidget(thesis)
        side.addWidget(thesis_box)

        root.addWidget(sidebar)

        # ---------------- CONTENIDO ----------------
        content = QtWidgets.QWidget()
        content.setObjectName("contentArea")
        main = QtWidgets.QVBoxLayout(content)
        main.setContentsMargins(18, 16, 18, 16)
        main.setSpacing(12)

        # Header
        header = QtWidgets.QHBoxLayout()
        title_box = QtWidgets.QVBoxLayout()
        title = QtWidgets.QLabel("SENSA TRAINING")
        title.setObjectName("mainTitle")
        subtitle = QtWidgets.QLabel(
            "Análisis del blanco + adición de Cu²⁺ + entrenamiento de modelos de regresión"
        )
        subtitle.setObjectName("mainSubtitle")
        title_box.addWidget(title)
        title_box.addWidget(subtitle)
        header.addLayout(title_box)
        header.addStretch()

        self.files_card = QtWidgets.QLabel("ARCHIVOS\n0")
        self.files_card.setObjectName("infoCard")
        self.files_card.setAlignment(QtCore.Qt.AlignCenter)
        self.files_card.setMinimumWidth(110)

        self.cells_card = QtWidgets.QLabel("CELDAS VÁLIDAS\n0")
        self.cells_card.setObjectName("infoCardGreen")
        self.cells_card.setAlignment(QtCore.Qt.AlignCenter)
        self.cells_card.setMinimumWidth(130)

        self.rows_card = QtWidgets.QLabel("DATASET ML\n0 celdas")
        self.rows_card.setObjectName("infoCardPurple")
        self.rows_card.setAlignment(QtCore.Qt.AlignCenter)
        self.rows_card.setMinimumWidth(125)

        self.status_label = QtWidgets.QLabel("SIN DATASET")
        self.status_label.setObjectName("statusDanger")
        self.status_label.setAlignment(QtCore.Qt.AlignCenter)
        self.status_label.setMinimumWidth(130)

        header.addWidget(self.files_card)
        header.addWidget(self.cells_card)
        header.addWidget(self.rows_card)
        header.addWidget(self.status_label)
        main.addLayout(header)

        # Cuerpo
        body = QtWidgets.QHBoxLayout()
        body.setSpacing(12)

        # ---------------- IZQUIERDA ----------------
        left_panel = QtWidgets.QVBoxLayout()
        left_panel.setSpacing(12)

        dataset_group = QtWidgets.QGroupBox("1   CARGA Y DETECCIÓN DE CELDAS")
        dataset_group.setObjectName("groupBlue")
        dataset_layout = QtWidgets.QVBoxLayout(dataset_group)
        dataset_layout.setContentsMargins(14, 18, 14, 14)
        dataset_layout.setSpacing(8)

        self.btn_load_files = QtWidgets.QPushButton("▣  CARGAR CSV INDIVIDUALES")
        self.btn_load_files.setObjectName("btnPrimary")
        self.btn_load_folder = QtWidgets.QPushButton("▤  CARGAR CARPETA")
        self.btn_load_folder.setObjectName("btnSuccess")
        self.btn_detect = QtWidgets.QPushButton("✓  DETECTAR Y VALIDAR CELDAS")
        self.btn_detect.setObjectName("btnTeal")
        self.btn_extract = QtWidgets.QPushButton("✦  PROCESAR PROTOCOLO COMPLETO")
        self.btn_extract.setObjectName("btnAccent")
        self.btn_clear = QtWidgets.QPushButton("⌫  LIMPIAR TODO")
        self.btn_clear.setObjectName("btnDanger")

        for button in [
            self.btn_load_files,
            self.btn_load_folder,
            self.btn_detect,
            self.btn_extract,
            self.btn_clear,
        ]:
            button.setCursor(QtCore.Qt.PointingHandCursor)
            button.setMinimumHeight(36)
            dataset_layout.addWidget(button)

        files_label = QtWidgets.QLabel("CELDAS DETECTADAS")
        files_label.setObjectName("sectionLabel")
        dataset_layout.addWidget(files_label)

        self.cell_list = QtWidgets.QListWidget()
        self.cell_list.setObjectName("fileList")
        self.cell_list.setMinimumHeight(170)
        dataset_layout.addWidget(self.cell_list)

        self.protocol_detail = QtWidgets.QTextEdit()
        self.protocol_detail.setReadOnly(True)
        self.protocol_detail.setObjectName("protocolConsole")
        self.protocol_detail.setMaximumHeight(150)
        self.protocol_detail.setPlaceholderText("Aquí se mostrará la validación de cada celda.")
        dataset_layout.addWidget(self.protocol_detail)

        self.btn_normalization = QtWidgets.QPushButton("◫  REFERENCIA Y NORMALIZACIÓN")
        self.btn_normalization.setObjectName("btnPrimary")
        self.btn_normalization.setCursor(QtCore.Qt.PointingHandCursor)
        self.btn_normalization.setMinimumHeight(36)
        dataset_layout.addWidget(self.btn_normalization)

        self.normalization_label = QtWidgets.QLabel("NORMALIZACIÓN: NO CONFIGURADA")
        self.normalization_label.setObjectName("sectionLabel")
        self.normalization_label.setWordWrap(True)
        dataset_layout.addWidget(self.normalization_label)

        left_panel.addWidget(dataset_group, 3)

        train_group = QtWidgets.QGroupBox("4   MODELOS")
        train_group.setObjectName("groupTeal")
        train_layout = QtWidgets.QFormLayout(train_group)
        train_layout.setContentsMargins(14, 18, 14, 14)
        train_layout.setSpacing(8)

        self.model_combo = QtWidgets.QComboBox()
        self.model_combo.addItems(MODEL_NAMES)

        self.cv_folds = QtWidgets.QSpinBox()
        self.cv_folds.setRange(2, 10)
        self.cv_folds.setValue(5)

        self.random_state = QtWidgets.QSpinBox()
        self.random_state.setRange(0, 9999)
        self.random_state.setValue(42)

        train_layout.addRow("Modelo", self.model_combo)
        train_layout.addRow("Folds CV", self.cv_folds)
        train_layout.addRow("Random state", self.random_state)

        self.btn_train = QtWidgets.QPushButton("➤  EVALUAR MODELO")
        self.btn_train.setObjectName("btnTrain")
        self.btn_compare = QtWidgets.QPushButton("★  COMPARAR LOS 6 MODELOS")
        self.btn_compare.setObjectName("btnCompare")
        self.btn_save_model = QtWidgets.QPushButton("▣  EXPORTAR MODELO (.PKL)")
        self.btn_save_model.setObjectName("btnOutline")
        self.btn_export_onnx = QtWidgets.QPushButton("◇  EXPORTAR APP (.ONNX)")
        self.btn_export_onnx.setObjectName("btnOutline")
        self.btn_export_features = QtWidgets.QPushButton("▦  EXPORTAR DATASET PROCESADO")
        self.btn_export_features.setObjectName("btnOutlineTeal")

        for button in [
            self.btn_train,
            self.btn_compare,
            self.btn_save_model,
            self.btn_export_onnx,
            self.btn_export_features,
        ]:
            button.setCursor(QtCore.Qt.PointingHandCursor)
            button.setMinimumHeight(35)
            train_layout.addRow(button)

        left_panel.addWidget(train_group, 2)
        body.addLayout(left_panel, 1)

        # ---------------- CENTRO ----------------
        center_panel = QtWidgets.QVBoxLayout()
        center_panel.setSpacing(12)

        table_group = QtWidgets.QGroupBox("2   CELDAS / DATASET MAESTRO")
        table_group.setObjectName("groupPurple")
        table_layout = QtWidgets.QVBoxLayout(table_group)
        table_layout.setContentsMargins(12, 18, 12, 12)

        self.table = QtWidgets.QTableWidget()
        self.table.setObjectName("dataTable")
        self.table.setAlternatingRowColors(True)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setStretchLastSection(True)
        table_layout.addWidget(self.table)
        center_panel.addWidget(table_group, 3)

        metrics_group = QtWidgets.QGroupBox("5   RESULTADOS")
        metrics_group.setObjectName("groupOrange")
        metrics_layout = QtWidgets.QVBoxLayout(metrics_group)
        metrics_layout.setContentsMargins(12, 18, 12, 12)

        metric_cards = QtWidgets.QHBoxLayout()
        metric_cards.setSpacing(8)
        self.metric_r2 = QtWidgets.QLabel("R² SCORE\n--")
        self.metric_mae = QtWidgets.QLabel("MAE (ppm)\n--")
        self.metric_rmse = QtWidgets.QLabel("RMSE (ppm)\n--")
        for widget, name in [
            (self.metric_r2, "metricBlue"),
            (self.metric_mae, "metricGreen"),
            (self.metric_rmse, "metricOrange"),
        ]:
            widget.setObjectName(name)
            widget.setAlignment(QtCore.Qt.AlignCenter)
            widget.setMinimumHeight(62)
            metric_cards.addWidget(widget)
        metrics_layout.addLayout(metric_cards)

        self.metrics_text = QtWidgets.QTextEdit()
        self.metrics_text.setReadOnly(True)
        self.metrics_text.setObjectName("metricsConsole")
        self.metrics_text.setPlaceholderText(
            "Primero detecte las celdas y procese el protocolo completo."
        )
        metrics_layout.addWidget(self.metrics_text)
        center_panel.addWidget(metrics_group, 2)
        body.addLayout(center_panel, 2)

        # ---------------- DERECHA ----------------
        right_panel = QtWidgets.QVBoxLayout()
        right_panel.setSpacing(12)

        graph_group_1 = QtWidgets.QGroupBox("3   PROTOCOLO DE LA CELDA")
        graph_group_1.setObjectName("groupGreen")
        graph_layout_1 = QtWidgets.QVBoxLayout(graph_group_1)
        graph_layout_1.setContentsMargins(10, 18, 10, 10)
        self.canvas_curve = MplCanvas("CV blanco vs CV Cu", "Voltaje (V)", "Corriente (µA)")
        graph_layout_1.addWidget(self.canvas_curve)
        right_panel.addWidget(graph_group_1, 1)

        graph_group_2 = QtWidgets.QGroupBox("6   PREDICCIÓN VS VALOR REAL")
        graph_group_2.setObjectName("groupCyan")
        graph_layout_2 = QtWidgets.QVBoxLayout(graph_group_2)
        graph_layout_2.setContentsMargins(10, 18, 10, 10)
        self.canvas_pred = MplCanvas(
            "Concentración real vs predicha",
            "Concentración real (ppm)",
            "Concentración predicha (ppm)",
        )
        graph_layout_2.addWidget(self.canvas_pred)
        right_panel.addWidget(graph_group_2, 1)
        body.addLayout(right_panel, 2)

        main.addLayout(body)
        root.addWidget(content, 1)

        self.apply_styles()

        # ---------------- SIGNALS ----------------
        self.btn_load_files.clicked.connect(self.load_csv_files)
        self.btn_load_folder.clicked.connect(self.load_csv_folder)
        self.btn_detect.clicked.connect(self.detect_cells)
        self.btn_extract.clicked.connect(self.extract_features)
        self.btn_train.clicked.connect(self.train_model)
        self.btn_compare.clicked.connect(self.compare_all_models)
        self.btn_save_model.clicked.connect(self.save_model)
        self.btn_export_onnx.clicked.connect(self.export_onnx_model)
        self.btn_export_features.clicked.connect(self.export_features)
        self.btn_clear.clicked.connect(self.clear_all)
        self.btn_normalization.clicked.connect(self.open_normalization_dialog)
        self.cell_list.currentRowChanged.connect(self.plot_selected_cell)

    def apply_styles(self):
        self.setStyleSheet("""
            QWidget { font-family: 'Segoe UI'; font-size: 10pt; color: #0F172A; }
            #centralWidget, #contentArea { background-color: #F4F7FB; }

            #sidebar { background-color: #071A33; border-right: 1px solid #0E2A4F; }
            #brandIcon { color: #38BDF8; font-size: 44px; font-weight: bold; }
            #brandTitle { color: white; font-size: 18px; font-weight: 900; letter-spacing: 1px; }
            #brandSubtitle { color: #38BDF8; font-size: 17px; font-weight: 800; letter-spacing: 1px; }
            #brandDescription { color: #B8C7DB; font-size: 9pt; }
            #navButton, #navActive {
                text-align: left; padding-left: 16px; border-radius: 8px;
                color: #D7E2F1; background-color: #0C294A;
                border: 1px solid #12365E; font-weight: 600;
            }
            #navButton:hover { background-color: #123C69; }
            #navActive { background-color: #155EEF; color: white; border: 1px solid #2F74FF; }
            #thesisBox { background-color: #0A2341; border: 1px solid #123A67; border-radius: 12px; }
            #flaskIcon { color: #38BDF8; font-size: 38px; }
            #cuLabel { color: white; font-size: 18px; font-weight: 800; }
            #thesisLabel { color: #C7D7EA; font-size: 9pt; }

            #mainTitle { color: #111827; font-size: 24px; font-weight: 900; letter-spacing: 0.5px; }
            #mainSubtitle { color: #475569; font-size: 10pt; }
            #infoCard, #infoCardGreen, #infoCardPurple {
                background: white; border: 1px solid #D7E1EE; border-radius: 10px;
                padding: 8px 12px; font-weight: 700; color: #1D4ED8;
            }
            #infoCardGreen { color: #059669; }
            #infoCardPurple { color: #7C3AED; }
            #statusDanger, #statusInfo, #statusSuccess, #statusModel {
                color: white; border-radius: 10px; padding: 10px 14px; font-weight: 800;
            }
            #statusDanger { background-color: #C62828; }
            #statusInfo { background-color: #2563EB; }
            #statusSuccess { background-color: #059669; }
            #statusModel { background-color: #7C3AED; }

            QGroupBox {
                background-color: white; border: 1px solid #D9E2EF; border-radius: 12px;
                margin-top: 14px; padding-top: 8px; font-weight: 800;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 14px; padding: 2px 8px; background: white; }

            QPushButton {
                background-color: #FFFFFF; border-radius: 8px; padding: 8px 12px; font-weight: 800;
            }
            #btnPrimary { color: #155EEF; border: 2px solid #155EEF; }
            #btnSuccess { color: #059669; border: 2px solid #16A66A; }
            #btnTeal { color: #0F7490; border: 2px solid #0F7490; }
            #btnAccent { color: #D97706; border: 2px solid #F59E0B; }
            #btnDanger { color: #E11D48; border: 2px solid #E11D48; }
            #btnTrain { color: #6D28D9; border: 2px solid #7C3AED; }
            #btnCompare { color: #9333EA; border: 2px solid #A855F7; }
            #btnOutline { color: #155EEF; border: 2px solid #155EEF; }
            #btnOutlineTeal { color: #0F7490; border: 2px solid #0F7490; }
            QPushButton:hover { background-color: #F8FAFC; }
            QPushButton:disabled { color: #94A3B8; border-color: #CBD5E1; }

            #sectionLabel { color: #334155; font-size: 9pt; font-weight: 800; padding-top: 4px; }
            #fileList, #dataTable {
                background-color: #FBFDFF; border: 1px solid #D8E2EE; border-radius: 8px;
                gridline-color: #E5EBF3; alternate-background-color: #F7FAFD;
                selection-background-color: #DCE9FF; selection-color: #0F172A;
            }
            #fileList::item { padding: 7px; border-bottom: 1px solid #EDF2F7; }
            #protocolConsole {
                background-color: #F8FAFC; color: #334155; border: 1px solid #D8E2EE;
                border-radius: 8px; padding: 8px; font-family: Consolas; font-size: 9pt;
            }
            QHeaderView::section {
                background-color: #EAF0F8; color: #233A63; border: none;
                border-right: 1px solid #D7E1EE; border-bottom: 1px solid #D7E1EE;
                padding: 7px; font-weight: 800;
            }
            QComboBox, QSpinBox, QDoubleSpinBox {
                background-color: white; border: 1px solid #C8D4E3; border-radius: 6px;
                padding: 5px 8px; min-height: 24px;
            }
            #metricBlue, #metricGreen, #metricOrange {
                background-color: #F8FBFF; border: 1px solid #D8E4F3; border-radius: 9px;
                font-weight: 800; color: #155EEF;
            }
            #metricGreen { color: #059669; background-color: #F3FCF8; border-color: #CDEBDE; }
            #metricOrange { color: #EA580C; background-color: #FFF8F2; border-color: #F6D8BF; }
            #metricsConsole {
                background-color: #081A33; color: #DFF7EA; border: 1px solid #173A63;
                border-radius: 10px; padding: 10px; font-family: Consolas; font-size: 10pt;
            }
        """)

    # =====================================================
    # CARGA DE ARCHIVOS
    # =====================================================

    def load_csv_files(self):
        paths, _ = QtWidgets.QFileDialog.getOpenFileNames(
            self,
            "Seleccionar archivos CSV",
            "",
            "CSV Files (*.csv)",
        )
        if paths:
            self.files.extend(paths)
            self.files = list(dict.fromkeys(self.files))
            self.files.sort(key=self.file_sort_key)
            self.after_files_loaded()

    def load_csv_folder(self):
        folder = QtWidgets.QFileDialog.getExistingDirectory(
            self,
            "Seleccionar carpeta con CSV",
        )
        if folder:
            # Busca también en subcarpetas para permitir una carpeta por celda.
            paths = glob.glob(os.path.join(folder, "**", "*.csv"), recursive=True)
            self.files.extend(paths)
            self.files = list(dict.fromkeys(self.files))
            self.files.sort(key=self.file_sort_key)
            self.after_files_loaded()

    def after_files_loaded(self):
        self.files_card.setText(f"ARCHIVOS\n{len(self.files)}")
        self.set_status(f"{len(self.files)} CSV CARGADOS", "statusInfo")
        self.metrics_text.append(
            f"\nArchivos cargados: {len(self.files)}\n"
            "Siguiente paso: DETECTAR Y VALIDAR CELDAS."
        )
        # La detección automática se realiza también al cargar para agilizar el flujo.
        self.detect_cells(show_message=False)

    # =====================================================
    # LECTURA / NORMALIZACION DE CSV
    # =====================================================

    def read_dataset_csv(self, path):
        encodings = ["utf-8-sig", "utf-8", "latin1"]
        separators = [",", ";", "\t", None]
        last_error = None

        for enc in encodings:
            for sep in separators:
                try:
                    df = pd.read_csv(path, sep=sep, engine="python", encoding=enc)
                    df.columns = df.columns.astype(str).str.strip()
                    if len(df.columns) == 1:
                        continue
                    return df
                except Exception as e:
                    last_error = e

        raise ValueError(f"No se pudo leer el CSV. Error: {last_error}")

    def parse_numeric_column(self, df, column_name, path=None):
        if column_name not in df.columns:
            raise ValueError(f"Falta la columna {column_name}")

        def clean_value(value):
            if pd.isna(value):
                return np.nan
            if isinstance(value, (int, float, np.integer, np.floating)):
                return float(value)

            text = str(value).strip().replace("\u00a0", "").replace(" ", "")
            if "," in text and "." in text:
                if text.rfind(",") > text.rfind("."):
                    text = text.replace(".", "").replace(",", ".")
                else:
                    text = text.replace(",", "")
            elif "," in text:
                text = text.replace(",", ".")
            return float(text)

        try:
            return df[column_name].map(clean_value).astype(float)
        except Exception as e:
            filename = os.path.basename(path) if path else "CSV"
            raise ValueError(
                f"No se pudo convertir {column_name} a número en {filename}. Detalle: {e}"
            )

    def validate_csv(self, df):
        columns = set(df.columns)
        old_ok = all(col in columns for col in OLD_REQUIRED_COLUMNS)

        new_base_ok = all(col in columns for col in NEW_REQUIRED_COLUMNS)
        new_voltage_ok = any(col in columns for col in VOLTAGE_CANDIDATES)
        new_current_ok = (
            "Corriente_filtrada_uA" in columns or "Corriente_uA" in columns
        )
        new_target_ok = any(col in columns for col in TARGET_CANDIDATES)
        new_ok = new_base_ok and new_voltage_ok and new_current_ok and new_target_ok

        if old_ok:
            return True, "antiguo", None
        if new_ok:
            return True, "nuevo", None

        missing = []
        for col in NEW_REQUIRED_COLUMNS:
            if col not in columns:
                missing.append(col)
        if not new_voltage_ok:
            missing.append("Vset / Vset_V / Vce_calc")
        if not new_current_ok:
            missing.append("Corriente_filtrada_uA o Corriente_uA")
        if not new_target_ok:
            missing.append("Concentracion_Cu_ppm / Concentracion_ppm / Concentracion_Cu_ppb")

        return False, None, ", ".join(missing)

    def normalize_dataset(self, df, path=None):
        valid, csv_format, missing = self.validate_csv(df)
        if not valid:
            filename = os.path.basename(path) if path else "CSV"
            raise ValueError(
                f"El archivo {filename} no tiene el formato esperado. Faltan: {missing}"
            )

        normalized = pd.DataFrame()

        if csv_format == "nuevo":
            normalized["Tiempo_s"] = self.parse_numeric_column(df, "Tiempo_ms", path) / 1000.0

            # Para análisis electroquímico se prioriza Vset. Si no está disponible,
            # se conserva compatibilidad con archivos anteriores mediante Vce_calc.
            voltage_col = next(col for col in VOLTAGE_CANDIDATES if col in df.columns)
            normalized["Voltaje_V"] = self.parse_numeric_column(df, voltage_col, path)

            current_col = (
                "Corriente_filtrada_uA"
                if "Corriente_filtrada_uA" in df.columns
                else "Corriente_uA"
            )
            normalized["Corriente_uA"] = self.parse_numeric_column(df, current_col, path)
            normalized["Tipo"] = df["Modo"].astype(str).str.strip().str.upper()

            if "Concentracion_Cu_ppm" in df.columns:
                normalized["Concentracion_ppm"] = self.parse_numeric_column(
                    df, "Concentracion_Cu_ppm", path
                )
            elif "Concentracion_ppm" in df.columns:
                normalized["Concentracion_ppm"] = self.parse_numeric_column(
                    df, "Concentracion_ppm", path
                )
            else:
                normalized["Concentracion_ppm"] = (
                    self.parse_numeric_column(df, "Concentracion_Cu_ppb", path) / 1000.0
                )

            # Si el nombre del archivo declara explícitamente CuXXppm/CuXXppb,
            # esa etiqueta experimental prevalece y evita ambigüedades de versiones antiguas.
            if path:
                upper_name = os.path.basename(path).upper()
                m_ppm = re.search(r"CU\s*([0-9]+(?:[\.,][0-9]+)?)\s*PPM", upper_name)
                m_ppb = re.search(r"CU\s*([0-9]+(?:[\.,][0-9]+)?)\s*PPB", upper_name)
                if m_ppm:
                    normalized["Concentracion_ppm"] = float(m_ppm.group(1).replace(",", "."))
                elif m_ppb:
                    normalized["Concentracion_ppm"] = float(m_ppb.group(1).replace(",", ".")) / 1000.0

            if "Ciclo" in df.columns:
                normalized["Ciclo"] = pd.to_numeric(df["Ciclo"], errors="coerce")

        else:
            normalized["Tiempo_s"] = self.parse_numeric_column(df, "Tiempo_s", path)
            normalized["Voltaje_V"] = self.parse_numeric_column(df, "Voltaje_V", path)
            normalized["Corriente_uA"] = self.parse_numeric_column(df, "Corriente_uA", path)
            normalized["Tipo"] = df["Tipo"].astype(str).str.strip().str.upper()
            normalized["Concentracion_ppm"] = self.parse_numeric_column(
                df, "Concentracion_ppm", path
            )
            if "Ciclo" in df.columns:
                normalized["Ciclo"] = pd.to_numeric(df["Ciclo"], errors="coerce")

        required = [
            "Tiempo_s",
            "Voltaje_V",
            "Corriente_uA",
            "Tipo",
            "Concentracion_ppm",
        ]
        normalized = normalized.replace([np.inf, -np.inf], np.nan)
        normalized = normalized.dropna(subset=required).copy()

        if normalized.empty:
            filename = os.path.basename(path) if path else "CSV"
            raise ValueError(f"El archivo {filename} no contiene filas válidas.")

        return normalized, csv_format

    # =====================================================
    # METADATOS / DETECCION DE PROTOCOLO
    # =====================================================

    def file_sort_key(self, path):
        name = os.path.basename(path)
        # Formato habitual: YYYYMMDD_HHMMSS_...
        m = re.search(r"(20\d{6})[_-]?(\d{6})", name)
        if m:
            return (m.group(1) + m.group(2), name.lower())
        try:
            return (f"{os.path.getmtime(path):020.3f}", name.lower())
        except Exception:
            return (name.lower(), name.lower())

    def infer_file_metadata(self, path):
        name = os.path.basename(path)
        upper_name = name.upper()

        exp_type = None
        if re.search(r"(?:^|[_\-])LSV(?:[_\-]|$)", upper_name):
            exp_type = "LSV"
        elif re.search(r"(?:^|[_\-])CV(?:[_\-]|$)", upper_name):
            exp_type = "CV"
        elif re.search(r"(?:^|[_\-])CA(?:[_\-]|$)", upper_name):
            exp_type = "CA"

        concentration = None
        m_ppm = re.search(r"CU\s*([0-9]+(?:[\.,][0-9]+)?)\s*PPM", upper_name)
        m_ppb = re.search(r"CU\s*([0-9]+(?:[\.,][0-9]+)?)\s*PPB", upper_name)
        if m_ppm:
            concentration = float(m_ppm.group(1).replace(",", "."))
        elif m_ppb:
            concentration = float(m_ppb.group(1).replace(",", ".")) / 1000.0

        file_id = None
        m_id = re.search(r"(?:^|[_\-])ID\s*([0-9]+)", upper_name)
        if m_id:
            file_id = int(m_id.group(1))

        # Si falta información en el nombre, se inspecciona el CSV.
        if exp_type is None or concentration is None:
            try:
                raw = self.read_dataset_csv(path)
                df, _ = self.normalize_dataset(raw, path)
                if exp_type is None:
                    exp_type = str(df["Tipo"].iloc[0]).strip().upper()
                    if "LSV" in exp_type:
                        exp_type = "LSV"
                    elif "CV" in exp_type:
                        exp_type = "CV"
                    elif "CA" in exp_type:
                        exp_type = "CA"
                if concentration is None:
                    concentration = float(df["Concentracion_ppm"].iloc[0])
            except Exception:
                pass

        return {
            "path": path,
            "name": name,
            "type": exp_type,
            "concentration_ppm": concentration,
            "file_id": file_id,
            "folder": os.path.dirname(path),
        }

    @staticmethod
    def same_concentration(values, tol=1e-6):
        clean = [v for v in values if v is not None and np.isfinite(v)]
        if not clean:
            return False
        return max(clean) - min(clean) <= tol

    def validate_protocol_window(self, meta_window):
        if len(meta_window) != 7:
            return False, "Se requieren exactamente 7 archivos."

        expected_types = ["CA", "CV", "CA", "CV", "LSV", "LSV", "LSV"]
        actual_types = [m.get("type") for m in meta_window]
        if actual_types != expected_types:
            return False, f"Secuencia inválida: {actual_types}"

        blank_values = [meta_window[0]["concentration_ppm"], meta_window[1]["concentration_ppm"]]
        if any(v is None for v in blank_values):
            return False, "No se pudo determinar la concentración del blanco."
        if not self.same_concentration(blank_values) or abs(blank_values[0]) > 1e-6:
            return False, "CA/CV de blanco deben corresponder a 0 ppm."

        addition_values = [m["concentration_ppm"] for m in meta_window[2:]]
        if any(v is None for v in addition_values):
            return False, "No se pudo determinar la concentración de la adición."
        if not self.same_concentration(addition_values):
            return False, f"La concentración no coincide entre CA/CV/LSV: {addition_values}"

        return True, "Protocolo completo"

    def detect_cells(self, show_message=True):
        if not self.files:
            if show_message:
                QtWidgets.QMessageBox.warning(self, "Sin archivos", "Primero cargue archivos CSV.")
            return

        metadata = [self.infer_file_metadata(p) for p in self.files]

        # No se mezclan subcarpetas distintas. Si el usuario organiza una carpeta
        # por celda, cada subcarpeta se analiza de forma independiente; si todos
        # los CSV están juntos, se detectan secuencias consecutivas de 7 archivos.
        by_folder = OrderedDict()
        for item in sorted(metadata, key=lambda x: (x["folder"].lower(), self.file_sort_key(x["path"]))):
            by_folder.setdefault(item["folder"], []).append(item)

        cells = []
        unassigned = []
        cell_number = 1

        for folder, group in by_folder.items():
            group = sorted(group, key=lambda x: self.file_sort_key(x["path"]))
            i = 0
            while i < len(group):
                if i + 7 <= len(group):
                    window = group[i:i + 7]
                    ok, message = self.validate_protocol_window(window)
                    if ok:
                        concentration = float(window[2]["concentration_ppm"])
                        protocol = dict(zip(PROTOCOL_KEYS, [m["path"] for m in window]))
                        cells.append({
                            "cell_id": f"CELDA-{cell_number:03d}",
                            "concentration_ppm": concentration,
                            "protocol": protocol,
                            "metadata": window,
                            "status": "COMPLETA",
                            "message": message,
                        })
                        cell_number += 1
                        i += 7
                        continue

                unassigned.append(group[i])
                i += 1

        self.cells = cells
        self.unassigned_files = unassigned
        self.feature_df = None
        self.model = None
        self.model_results = None
        self.best_model_name = None
        self.normalization_enabled = False
        self.reference_cell_id = None
        self.normalization_factors = {}
        if hasattr(self, "normalization_label"):
            self.normalization_label.setText("NORMALIZACIÓN: NO CONFIGURADA")

        self.update_cell_list()
        self.show_protocol_table()

        self.cells_card.setText(f"CELDAS VÁLIDAS\n{len(self.cells)}")
        self.rows_card.setText("DATASET ML\n0 celdas")

        if self.cells:
            self.set_status("PROTOCOLO VALIDADO", "statusSuccess")
        else:
            self.set_status("SIN CELDAS VÁLIDAS", "statusDanger")

        self.metrics_text.append(
            "\n====================================\n"
            "VALIDACIÓN DEL PROTOCOLO\n"
            "====================================\n"
            f"Archivos cargados: {len(self.files)}\n"
            f"Celdas completas detectadas: {len(self.cells)}\n"
            f"Archivos no asignados: {len(self.unassigned_files)}\n"
        )

        if self.unassigned_files:
            self.metrics_text.append("\nARCHIVOS NO ASIGNADOS:\n")
            for item in self.unassigned_files:
                self.metrics_text.append(f" - {item['name']}")

        if show_message:
            QtWidgets.QMessageBox.information(
                self,
                "Detección terminada",
                f"Celdas completas: {len(self.cells)}\n"
                f"Archivos no asignados: {len(self.unassigned_files)}",
            )

    def update_cell_list(self):
        self.cell_list.clear()
        for cell in self.cells:
            self.cell_list.addItem(
                f"✓ {cell['cell_id']}   |   {cell['concentration_ppm']:g} ppm"
            )
        if self.unassigned_files:
            self.cell_list.addItem(f"⚠ {len(self.unassigned_files)} archivo(s) no asignado(s)")

    def show_protocol_table(self):
        if not self.cells:
            self.table.clear()
            self.table.setRowCount(0)
            self.table.setColumnCount(0)
            return

        rows = []
        for cell in self.cells:
            row = {
                "Celda": cell["cell_id"],
                "Concentracion_ppm": cell["concentration_ppm"],
                "CA_blanco": os.path.basename(cell["protocol"]["CA_BLANK"]),
                "CV_blanco": os.path.basename(cell["protocol"]["CV_BLANK"]),
                "CA_Cu": os.path.basename(cell["protocol"]["CA_CU"]),
                "CV_Cu": os.path.basename(cell["protocol"]["CV_CU"]),
                "LSV_1": os.path.basename(cell["protocol"]["LSV_1"]),
                "LSV_2": os.path.basename(cell["protocol"]["LSV_2"]),
                "LSV_3": os.path.basename(cell["protocol"]["LSV_3"]),
                "Estado": cell["status"],
            }
            rows.append(row)
        self.show_dataframe(pd.DataFrame(rows))

    # =====================================================
    # ANALISIS ELECTROQUIMICO
    # =====================================================

    def load_raw_normalized(self, path):
        """Carga y homogeneiza un CSV sin aplicar la normalización por referencia."""
        raw = self.read_dataset_csv(path)
        df, _ = self.normalize_dataset(raw, path)
        return df

    def protocol_key_for_path(self, path):
        target = os.path.abspath(path)
        for cell in self.cells:
            for key, candidate in cell["protocol"].items():
                if os.path.abspath(candidate) == target:
                    return key
        return None

    def load_normalized(self, path):
        """Carga un CSV y, si está activada, normaliza SOLO la corriente.

        CA blanco se divide por CA blanco de referencia, CV blanco por CV blanco,
        CA Cu por CA Cu, CV Cu por CV Cu y cada LSV por su LSV homóloga.
        Tiempo y voltaje conservan sus unidades originales.
        """
        df = self.load_raw_normalized(path)
        if self.normalization_enabled:
            key = self.protocol_key_for_path(path)
            factor = self.normalization_factors.get(key)
            if key is None or factor is None or not np.isfinite(factor) or abs(factor) <= EPS:
                raise ValueError(f"No existe un factor de normalización válido para {os.path.basename(path)}")
            df = df.copy()
            df["Corriente_uA"] = df["Corriente_uA"].astype(float) / float(factor)
        return df

    def calculate_reference_factors(self, cell):
        factors = {}
        details = []
        for key in PROTOCOL_KEYS:
            path = cell["protocol"][key]
            df = self.load_raw_normalized(path)
            current = df["Corriente_uA"].to_numpy(dtype=float)
            if len(current) == 0:
                raise ValueError(f"{PROTOCOL_LABELS[key]} no contiene datos de corriente.")
            # Se usa la máxima magnitud de corriente para conservar una escala estable
            # incluso cuando una técnica produce corriente predominantemente negativa.
            idx = int(np.argmax(np.abs(current)))
            factor = float(abs(current[idx]))
            if not np.isfinite(factor) or factor <= EPS:
                raise ValueError(f"Referencia inválida en {PROTOCOL_LABELS[key]}: máximo cercano a cero.")
            factors[key] = factor
            details.append((key, factor, float(df.iloc[idx]["Voltaje_V"]), os.path.basename(path)))
        return factors, details

    def apply_reference_cell(self, cell):
        factors, details = self.calculate_reference_factors(cell)
        self.normalization_factors = factors
        self.reference_cell_id = cell["cell_id"]
        self.normalization_enabled = True
        self.feature_df = None
        self.model = None
        self.model_results = None
        self.best_model_name = None
        self.rows_card.setText("DATASET ML\n0 celdas")
        self.normalization_label.setText(
            f"NORMALIZACIÓN ACTIVA: {cell['cell_id']} | {cell['concentration_ppm']:g} ppm"
        )
        self.set_status("REFERENCIA CONFIGURADA", "statusInfo")
        return details

    def open_normalization_dialog(self):
        if not self.cells:
            QtWidgets.QMessageBox.warning(self, "Sin celdas", "Primero detecte y valide las celdas.")
            return

        dialog = QtWidgets.QDialog(self)
        dialog.setWindowTitle("SENSA - Referencia y normalización de los 7 archivos")
        dialog.resize(1050, 720)
        layout = QtWidgets.QVBoxLayout(dialog)

        intro = QtWidgets.QLabel(
            "Seleccione la celda de referencia. Cada señal se normalizará contra el máximo de magnitud "
            "de su archivo homólogo de referencia. Voltaje y tiempo no se modifican."
        )
        intro.setWordWrap(True)
        layout.addWidget(intro)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("Celda de referencia:"))
        combo = QtWidgets.QComboBox()
        for cell in self.cells:
            combo.addItem(f"{cell['cell_id']}  |  {cell['concentration_ppm']:g} ppm", cell["cell_id"])
        # Por defecto selecciona la concentración más alta disponible (habitualmente 100 ppm).
        max_idx = max(range(len(self.cells)), key=lambda i: self.cells[i]["concentration_ppm"])
        combo.setCurrentIndex(max_idx)
        top.addWidget(combo, 1)
        apply_btn = QtWidgets.QPushButton("APLICAR COMO REFERENCIA")
        apply_btn.setObjectName("btnPrimary")
        top.addWidget(apply_btn)
        layout.addLayout(top)

        selector = QtWidgets.QComboBox()
        selector.addItems([PROTOCOL_LABELS[k] for k in PROTOCOL_KEYS])
        layout.addWidget(selector)

        table = QtWidgets.QTableWidget(7, 5)
        table.setHorizontalHeaderLabels(["Archivo", "Máx. |I| referencia", "V en máximo", "Nombre", "Estado"])
        table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(table, 1)

        canvas = MplCanvas("Original vs normalizado", "Eje experimental", "Corriente")
        canvas.setMinimumHeight(260)
        layout.addWidget(canvas, 2)

        info = QtWidgets.QLabel("Aún no se ha aplicado una referencia.")
        info.setWordWrap(True)
        layout.addWidget(info)

        def selected_cell():
            cid = combo.currentData()
            return next(c for c in self.cells if c["cell_id"] == cid)

        def refresh_preview():
            cell = selected_cell()
            key = PROTOCOL_KEYS[selector.currentIndex()]
            path = cell["protocol"][key]
            df = self.load_raw_normalized(path)
            current = df["Corriente_uA"].to_numpy(dtype=float)
            factor = float(np.max(np.abs(current)))
            xcol = "Tiempo_s" if key.startswith("CA") else "Voltaje_V"
            xlabel = "Tiempo (s)" if key.startswith("CA") else "Voltaje (V)"
            canvas.clear_plot()
            canvas.ax.plot(df[xcol], current, linewidth=1.6, label="Original (µA)")
            canvas.ax.plot(df[xcol], current / factor, linewidth=1.6, label="Normalizado")
            canvas.ax.set_title(f"{cell['cell_id']} - {PROTOCOL_LABELS[key]}")
            canvas.ax.set_xlabel(xlabel)
            canvas.ax.set_ylabel("Original / normalizado")
            canvas.ax.legend(fontsize=8)
            canvas.fig.tight_layout(pad=2.0)
            canvas.draw()

        def apply_ref():
            cell = selected_cell()
            try:
                details = self.apply_reference_cell(cell)
            except Exception as e:
                QtWidgets.QMessageBox.critical(dialog, "Referencia inválida", str(e))
                return
            for row, (key, factor, voltage, filename) in enumerate(details):
                values = [PROTOCOL_LABELS[key], f"{factor:.6g}", f"{voltage:.6g}", filename, "✓ LISTO"]
                for col, value in enumerate(values):
                    table.setItem(row, col, QtWidgets.QTableWidgetItem(value))
            table.resizeColumnsToContents()
            info.setText(
                f"Referencia activa: {cell['cell_id']} ({cell['concentration_ppm']:g} ppm). "
                "Al procesar el protocolo, las 7 señales de TODAS las celdas se normalizarán "
                "contra su archivo homólogo de esta referencia."
            )
            refresh_preview()

        apply_btn.clicked.connect(apply_ref)
        selector.currentIndexChanged.connect(refresh_preview)
        combo.currentIndexChanged.connect(refresh_preview)
        refresh_preview()
        dialog.exec_()

    @staticmethod
    def linear_slope(x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        if len(x) < 2 or np.allclose(x, x[0]):
            return 0.0
        return float(np.polyfit(x, y, 1)[0])

    def extract_ca_features(self, df, prefix):
        t = df["Tiempo_s"].to_numpy(dtype=float)
        i = df["Corriente_uA"].to_numpy(dtype=float)

        n = len(i)
        edge = max(1, int(round(n * 0.10)))
        initial_mean = float(np.mean(i[:edge]))
        final_mean = float(np.mean(i[-edge:]))
        slope = self.linear_slope(t, i)

        if len(t) >= 3 and not np.allclose(t, t[0]):
            coeff = np.polyfit(t, i, 1)
            trend = np.polyval(coeff, t)
            noise = float(np.std(i - trend))
        else:
            noise = float(np.std(i))

        return {
            f"{prefix}_I_mean_uA": float(np.mean(i)),
            f"{prefix}_I_median_uA": float(np.median(i)),
            f"{prefix}_I_std_uA": float(np.std(i)),
            f"{prefix}_I_min_uA": float(np.min(i)),
            f"{prefix}_I_max_uA": float(np.max(i)),
            f"{prefix}_I_range_uA": float(np.max(i) - np.min(i)),
            f"{prefix}_I_initial_uA": initial_mean,
            f"{prefix}_I_final_uA": final_mean,
            f"{prefix}_Delta_final_initial_uA": float(final_mean - initial_mean),
            f"{prefix}_Slope_uA_s": slope,
            f"{prefix}_Noise_uA": noise,
            f"{prefix}_Duration_s": float(np.max(t) - np.min(t)),
        }

    def get_first_ascending_branch(self, df):
        work = df.copy().reset_index(drop=True)

        # Si existe ciclo, se usa el primer ciclo disponible.
        if "Ciclo" in work.columns and work["Ciclo"].notna().any():
            first_cycle = work["Ciclo"].dropna().min()
            work = work[work["Ciclo"] == first_cycle].copy().reset_index(drop=True)

        if len(work) < 4:
            return work

        v = work["Voltaje_V"].to_numpy(dtype=float)
        dv = np.diff(v)
        sign = np.sign(dv)
        # Rellena cambios cero con el signo anterior/siguiente para evitar cortes artificiales.
        for j in range(1, len(sign)):
            if sign[j] == 0:
                sign[j] = sign[j - 1]
        if len(sign) and sign[0] == 0:
            nz = np.flatnonzero(sign != 0)
            if len(nz):
                sign[0] = sign[nz[0]]

        segments = []
        start = 0
        current_sign = sign[0] if len(sign) else 0
        for j in range(1, len(sign)):
            if sign[j] != current_sign and sign[j] != 0:
                segments.append((start, j, current_sign))
                start = j
                current_sign = sign[j]
        if len(sign):
            segments.append((start, len(sign), current_sign))

        ascending = [seg for seg in segments if seg[2] > 0]
        if not ascending:
            # Fallback: ordenar por voltaje. Se marca como rama aproximada.
            return work.sort_values("Voltaje_V").reset_index(drop=True)

        # Primera rama ascendente con mayor cantidad de puntos entre las primeras candidatas.
        seg = ascending[0]
        branch = work.iloc[seg[0]:seg[1] + 1].copy().reset_index(drop=True)
        return branch

    def curve_roi_features(self, df, prefix, force_ascending=False):
        work = self.get_first_ascending_branch(df) if force_ascending else df.copy()
        work = work.sort_values("Voltaje_V").drop_duplicates("Voltaje_V").reset_index(drop=True)

        roi = work[(work["Voltaje_V"] >= ROI_MIN_V) & (work["Voltaje_V"] <= ROI_MAX_V)].copy()
        if len(roi) < 3:
            raise ValueError(
                f"{prefix}: no hay suficientes puntos en ROI {ROI_MIN_V:.2f}-{ROI_MAX_V:.2f} V."
            )

        v = roi["Voltaje_V"].to_numpy(dtype=float)
        i = roi["Corriente_uA"].to_numpy(dtype=float)

        idx_peak = int(np.argmax(i))
        i_peak = float(i[idx_peak])
        v_peak = float(v[idx_peak])

        baseline = np.linspace(i[0], i[-1], len(i))
        corrected = i - baseline
        idx_corr = int(np.argmax(corrected))
        corrected_peak = float(corrected[idx_corr])
        corrected_v = float(v[idx_corr])

        area = float(np.trapezoid(i, v))
        area_corrected = float(np.trapezoid(corrected, v))
        noise = float(np.std(corrected[:max(3, len(corrected) // 5)]))
        snr = float(abs(corrected_peak) / max(noise, EPS))

        half = corrected_peak / 2.0
        if corrected_peak > 0:
            above = np.where(corrected >= half)[0]
            width = float(v[above[-1]] - v[above[0]]) if len(above) >= 2 else 0.0
        else:
            width = 0.0

        return {
            f"{prefix}_I_peak_uA": i_peak,
            f"{prefix}_V_peak_V": v_peak,
            f"{prefix}_I_min_uA": float(np.min(i)),
            f"{prefix}_I_mean_uA": float(np.mean(i)),
            f"{prefix}_I_std_uA": float(np.std(i)),
            f"{prefix}_Area_uA_V": area,
            f"{prefix}_Slope_uA_V": self.linear_slope(v, i),
            f"{prefix}_Peak_corrected_uA": corrected_peak,
            f"{prefix}_V_peak_corrected_V": corrected_v,
            f"{prefix}_Area_corrected_uA_V": area_corrected,
            f"{prefix}_Peak_width_V": width,
            f"{prefix}_Noise_uA": noise,
            f"{prefix}_SNR": snr,
        }, roi

    def compare_cv_blank_vs_cu(self, blank_df, cu_df):
        blank_branch = self.get_first_ascending_branch(blank_df)
        cu_branch = self.get_first_ascending_branch(cu_df)

        blank_roi = blank_branch[
            (blank_branch["Voltaje_V"] >= ROI_MIN_V) &
            (blank_branch["Voltaje_V"] <= ROI_MAX_V)
        ].copy().sort_values("Voltaje_V").drop_duplicates("Voltaje_V")

        cu_roi = cu_branch[
            (cu_branch["Voltaje_V"] >= ROI_MIN_V) &
            (cu_branch["Voltaje_V"] <= ROI_MAX_V)
        ].copy().sort_values("Voltaje_V").drop_duplicates("Voltaje_V")

        if len(blank_roi) < 3 or len(cu_roi) < 3:
            raise ValueError("No hay suficientes puntos CV para comparar blanco vs Cu en el ROI.")

        v = cu_roi["Voltaje_V"].to_numpy(dtype=float)
        i_cu = cu_roi["Corriente_uA"].to_numpy(dtype=float)
        i_blank = np.interp(
            v,
            blank_roi["Voltaje_V"].to_numpy(dtype=float),
            blank_roi["Corriente_uA"].to_numpy(dtype=float),
        )
        delta = i_cu - i_blank

        idx = int(np.argmax(delta))
        delta_peak = float(delta[idx])
        v_delta_peak = float(v[idx])
        area_delta = float(np.trapezoid(delta, v))
        mean_delta = float(np.mean(delta))

        rel = delta / np.maximum(np.abs(i_blank), EPS)
        rel = np.clip(rel, -1000.0, 1000.0)

        return {
            "CV_Delta_I_peak_uA": delta_peak,
            "CV_Delta_V_peak_V": v_delta_peak,
            "CV_Delta_I_mean_uA": mean_delta,
            "CV_Delta_Area_uA_V": area_delta,
            "CV_Delta_relative_mean": float(np.mean(rel)),
            "CV_Delta_relative_peak": float(rel[idx]),
        }

    def aggregate_lsv_features(self, lsv_feature_dicts):
        result = {}
        keys = sorted(set().union(*(d.keys() for d in lsv_feature_dicts)))
        bases = sorted({re.sub(r"^LSV[123]_", "", key) for key in keys})

        # Además de conservar cada LSV individual, se calculan promedio, SD y CV.
        for base in bases:
            values = []
            for d in lsv_feature_dicts:
                matching = [v for k, v in d.items() if re.sub(r"^LSV[123]_", "", k) == base]
                if matching:
                    values.append(float(matching[0]))
            if not values:
                continue
            arr = np.asarray(values, dtype=float)
            mean = float(np.mean(arr))
            std = float(np.std(arr, ddof=0))
            result[f"LSV_mean_{base}"] = mean
            result[f"LSV_std_{base}"] = std
            if abs(mean) > EPS:
                result[f"LSV_cv_{base}"] = float(std / abs(mean))
            else:
                result[f"LSV_cv_{base}"] = 0.0

        return result

    def extract_features_from_cell(self, cell):
        p = cell["protocol"]

        ca_blank = self.load_normalized(p["CA_BLANK"])
        cv_blank = self.load_normalized(p["CV_BLANK"])
        ca_cu = self.load_normalized(p["CA_CU"])
        cv_cu = self.load_normalized(p["CV_CU"])
        lsv1 = self.load_normalized(p["LSV_1"])
        lsv2 = self.load_normalized(p["LSV_2"])
        lsv3 = self.load_normalized(p["LSV_3"])

        row = {
            "Celda": cell["cell_id"],
            "Concentracion_ppm": float(cell["concentration_ppm"]),
        }

        # CA blanco y CA con Cu
        ca_b_feat = self.extract_ca_features(ca_blank, "CA_BLANK")
        ca_cu_feat = self.extract_ca_features(ca_cu, "CA_CU")
        row.update(ca_b_feat)
        row.update(ca_cu_feat)

        # Diferencias de CA usando características homólogas.
        for metric in [
            "I_mean_uA",
            "I_median_uA",
            "I_std_uA",
            "I_min_uA",
            "I_max_uA",
            "I_range_uA",
            "I_initial_uA",
            "I_final_uA",
            "Delta_final_initial_uA",
            "Slope_uA_s",
            "Noise_uA",
        ]:
            b = ca_b_feat[f"CA_BLANK_{metric}"]
            c = ca_cu_feat[f"CA_CU_{metric}"]
            row[f"CA_DELTA_{metric}"] = float(c - b)

        # CV: primer barrido ascendente + ROI 0.20 a 0.60 V
        cv_b_feat, _ = self.curve_roi_features(cv_blank, "CV_BLANK", force_ascending=True)
        cv_cu_feat, _ = self.curve_roi_features(cv_cu, "CV_CU", force_ascending=True)
        row.update(cv_b_feat)
        row.update(cv_cu_feat)
        row.update(self.compare_cv_blank_vs_cu(cv_blank, cv_cu))

        # LSV individuales
        lsv_feature_dicts = []
        for idx, lsv_df in enumerate([lsv1, lsv2, lsv3], start=1):
            feat, _ = self.curve_roi_features(lsv_df, f"LSV{idx}", force_ascending=False)
            row.update(feat)
            lsv_feature_dicts.append(feat)

        # Reproducibilidad / promedio de LSV
        row.update(self.aggregate_lsv_features(lsv_feature_dicts))

        return row

    def extract_features(self):
        if not self.normalization_enabled:
            QtWidgets.QMessageBox.warning(
                self,
                "Normalización requerida",
                "Primero configure la CELDA DE REFERENCIA en 'REFERENCIA Y NORMALIZACIÓN'."
            )
            return
        if not self.cells:
            if self.files:
                self.detect_cells(show_message=False)
            if not self.cells:
                QtWidgets.QMessageBox.warning(
                    self,
                    "Sin celdas completas",
                    "No hay celdas completas validadas para procesar.",
                )
                return

        rows = []
        errors = []

        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            for cell in self.cells:
                try:
                    rows.append(self.extract_features_from_cell(cell))
                except Exception as e:
                    errors.append(f"{cell['cell_id']}: {e}")
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

        if not rows:
            detail = "\n".join(errors)
            QtWidgets.QMessageBox.critical(
                self,
                "Error",
                "No se pudo procesar ninguna celda.\n\n" + detail,
            )
            return

        self.feature_df = pd.DataFrame(rows)
        self.feature_df = self.feature_df.replace([np.inf, -np.inf], np.nan)

        # No se imputan valores silenciosamente. Una fila con NaN se reporta para revisión.
        numeric_cols = [c for c in self.feature_df.columns if c not in ["Celda"]]
        bad_rows = self.feature_df[numeric_cols].isna().any(axis=1)
        if bad_rows.any():
            for _, r in self.feature_df[bad_rows].iterrows():
                errors.append(f"{r['Celda']}: contiene una o más características NaN.")
            self.feature_df = self.feature_df[~bad_rows].reset_index(drop=True)

        self.show_dataframe(self.feature_df)
        self.rows_card.setText(f"DATASET ML\n{len(self.feature_df)} celdas")
        self.set_status("DATASET POR CELDA LISTO", "statusSuccess")

        self.metrics_text.append(
            "\n====================================\n"
            "PROCESAMIENTO ELECTROQUÍMICO\n"
            "====================================\n"
            f"Celdas procesadas correctamente: {len(self.feature_df)}\n"
            f"ROI CV/LSV: {ROI_MIN_V:.2f} a {ROI_MAX_V:.2f} V\n"
            f"Características numéricas: {len(self.feature_df.columns) - 2}\n"
            f"Errores/advertencias: {len(errors)}\n"
        )
        if errors:
            self.metrics_text.append("\nDETALLE:\n" + "\n".join(errors))

    # =====================================================
    # TABLA / DETALLE / GRAFICAS DE CELDA
    # =====================================================

    def show_dataframe(self, df):
        self.table.clear()
        self.table.setRowCount(len(df))
        self.table.setColumnCount(len(df.columns))
        self.table.setHorizontalHeaderLabels(list(df.columns))

        for r in range(len(df)):
            for c in range(len(df.columns)):
                value = df.iloc[r, c]
                if isinstance(value, float):
                    text = f"{value:.6g}"
                else:
                    text = str(value)
                self.table.setItem(r, c, QtWidgets.QTableWidgetItem(text))

        self.table.resizeColumnsToContents()

    def plot_selected_cell(self, index):
        if index < 0 or index >= len(self.cells):
            return

        cell = self.cells[index]
        p = cell["protocol"]

        detail_lines = [
            f"{cell['cell_id']} | {cell['concentration_ppm']:g} ppm",
            "",
        ]
        for key, label in PROTOCOL_LABELS.items():
            detail_lines.append(f"✓ {label}: {os.path.basename(p[key])}")
        self.protocol_detail.setPlainText("\n".join(detail_lines))

        try:
            cv_blank = self.load_normalized(p["CV_BLANK"])
            cv_cu = self.load_normalized(p["CV_CU"])
            b = self.get_first_ascending_branch(cv_blank)
            c = self.get_first_ascending_branch(cv_cu)

            self.canvas_curve.clear_plot()
            self.canvas_curve.ax.plot(
                b["Voltaje_V"], b["Corriente_uA"], linewidth=1.8, label="CV blanco"
            )
            self.canvas_curve.ax.plot(
                c["Voltaje_V"], c["Corriente_uA"], linewidth=1.8,
                label=f"CV Cu {cell['concentration_ppm']:g} ppm"
            )
            self.canvas_curve.ax.axvspan(ROI_MIN_V, ROI_MAX_V, alpha=0.08, label="ROI")
            self.canvas_curve.ax.set_title(
                f"{cell['cell_id']} - CV de subida del primer ciclo"
            )
            self.canvas_curve.ax.set_xlabel("Voltaje (V)")
            self.canvas_curve.ax.set_ylabel("Corriente (µA)")
            self.canvas_curve.ax.legend(fontsize=8, loc="best")
            self.canvas_curve.ax.grid(True)
            self.canvas_curve.fig.tight_layout(pad=2.0)
            self.canvas_curve.draw()
        except Exception as e:
            self.metrics_text.append(f"Error al graficar {cell['cell_id']}: {e}")

    # =====================================================
    # MACHINE LEARNING - 6 MODELOS
    # =====================================================

    def get_ml_xy(self):
        if self.feature_df is None or self.feature_df.empty:
            raise ValueError("Primero procese el protocolo completo de las celdas.")

        df = self.feature_df.copy()
        y = df["Concentracion_ppm"].astype(float)

        available = [c for c in ML_FEATURE_CANDIDATES if c in df.columns]
        missing = [c for c in ML_FEATURE_CANDIDATES if c not in df.columns]
        if missing:
            raise ValueError(
                "Faltan características obligatorias para ML: " + ", ".join(missing)
            )
        X = df[available].copy()

        non_numeric = [c for c in X.columns if not pd.api.types.is_numeric_dtype(X[c])]
        if non_numeric:
            raise ValueError(f"Hay características no numéricas: {non_numeric}")

        if X.isna().any().any():
            bad = list(X.columns[X.isna().any()])
            raise ValueError(f"Hay valores NaN en: {bad}")

        self.feature_columns = list(X.columns)
        return X, y

    def build_estimator(self, model_name, n_train=None):
        rs = self.random_state.value()

        if model_name == "PLS Regression":
            # n_components no puede superar número de features ni muestras de entrenamiento.
            max_comp = 5
            if self.feature_columns:
                max_comp = min(max_comp, len(self.feature_columns))
            if n_train is not None:
                max_comp = min(max_comp, max(1, int(n_train) - 1))
            n_comp = max(1, max_comp)
            return Pipeline([
                ("scaler", StandardScaler()),
                ("model", PLSRegression(n_components=n_comp, scale=False)),
            ])

        if model_name == "SVR":
            return Pipeline([
                ("scaler", StandardScaler()),
                ("model", SVR(kernel="rbf", C=10.0, epsilon=0.1, gamma="scale")),
            ])

        if model_name == "Random Forest Regressor":
            return RandomForestRegressor(
                n_estimators=300,
                random_state=rs,
                n_jobs=-1,
                min_samples_leaf=1,
            )

        if model_name == "Extra Trees Regressor":
            return ExtraTreesRegressor(
                n_estimators=300,
                random_state=rs,
                n_jobs=-1,
                min_samples_leaf=1,
            )

        if model_name == "Gradient Boosting Regressor":
            return GradientBoostingRegressor(
                n_estimators=200,
                random_state=rs,
                learning_rate=0.05,
                max_depth=2,
                loss="squared_error",
            )

        if model_name == "MLP Regressor":
            # El MLP requiere escalado porque las características electroquímicas
            # se encuentran en magnitudes diferentes. El Pipeline conserva el
            # escalado junto con el modelo para evaluación y exportación.
            return Pipeline([
                ("scaler", StandardScaler()),
                ("model", MLPRegressor(
                    hidden_layer_sizes=(64, 32),
                    activation="relu",
                    solver="adam",
                    alpha=0.0001,
                    learning_rate="adaptive",
                    learning_rate_init=0.001,
                    max_iter=3000,
                    early_stopping=True,
                    validation_fraction=0.20,
                    n_iter_no_change=100,
                    random_state=rs,
                )),
            ])

        raise ValueError(f"Modelo no reconocido: {model_name}")

    def evaluate_model(self, model_name):
        X, y = self.get_ml_xy()

        n = len(X)
        if n < 4:
            raise ValueError(
                "Se requieren al menos 4 celdas completas para evaluar un modelo. "
                "Para conclusiones confiables se recomienda disponer de muchas más."
            )

        folds = min(self.cv_folds.value(), n)
        if folds < 2:
            folds = 2

        # Como las concentraciones son niveles discretos (0, 1, 10, 50, 100 ppm, etc.),
        # se usa CV estratificada cuando hay suficientes réplicas por concentración.
        counts = y.value_counts()
        min_count = int(counts.min()) if len(counts) else 0
        if len(counts) > 1 and min_count >= 2:
            folds = min(folds, min_count)
            cv = StratifiedKFold(
                n_splits=folds,
                shuffle=True,
                random_state=self.random_state.value(),
            )
            cv_splitter = cv.split(X, y.astype(str))
            cv_name = "StratifiedKFold"
        else:
            cv = KFold(
                n_splits=folds,
                shuffle=True,
                random_state=self.random_state.value(),
            )
            cv_splitter = cv.split(X)
            cv_name = "KFold"

        estimator = self.build_estimator(model_name, n_train=n - int(np.ceil(n / folds)))
        y_pred = cross_val_predict(estimator, X, y, cv=cv_splitter, n_jobs=None)

        mae = float(mean_absolute_error(y, y_pred))
        rmse = float(np.sqrt(mean_squared_error(y, y_pred)))
        r2 = float(r2_score(y, y_pred)) if len(np.unique(y)) > 1 else np.nan

        # Error por concentración: MAE dentro de cada nivel de ppm.
        detail = pd.DataFrame({
            "Celda": self.feature_df["Celda"].values,
            "Real_ppm": y.values,
            "Predicho_ppm": y_pred,
        })
        detail["Error_abs_ppm"] = np.abs(detail["Predicho_ppm"] - detail["Real_ppm"])
        detail["Error_pct"] = np.where(
            np.abs(detail["Real_ppm"]) > EPS,
            detail["Error_abs_ppm"] / np.abs(detail["Real_ppm"]) * 100.0,
            np.nan,
        )

        per_concentration = (
            detail.groupby("Real_ppm", as_index=False)
            .agg(
                n=("Celda", "count"),
                pred_mean_ppm=("Predicho_ppm", "mean"),
                pred_std_ppm=("Predicho_ppm", "std"),
                MAE_ppm=("Error_abs_ppm", "mean"),
            )
            .sort_values("Real_ppm")
        )

        # Modelo final para exportación: se ajusta a todo el dataset DESPUÉS de evaluar OOF.
        final_estimator = self.build_estimator(model_name, n_train=n)
        final_estimator.fit(X, y)

        return {
            "model_name": model_name,
            "estimator": final_estimator,
            "R2": r2,
            "MAE": mae,
            "RMSE": rmse,
            "folds": folds,
            "cv_method": cv_name,
            "predictions": detail,
            "per_concentration": per_concentration,
        }

    def train_model(self):
        model_name = self.model_combo.currentText()
        try:
            result = self.evaluate_model(model_name)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "No se pudo evaluar", str(e))
            return

        self.model = result["estimator"]
        self.model_name = model_name
        self.metrics = {k: result[k] for k in ["R2", "MAE", "RMSE", "folds"]}

        self.metric_r2.setText(
            "R² SCORE\n--" if np.isnan(result["R2"]) else f"R² SCORE\n{result['R2']:.4f}"
        )
        self.metric_mae.setText(f"MAE (ppm)\n{result['MAE']:.4f}")
        self.metric_rmse.setText(f"RMSE (ppm)\n{result['RMSE']:.4f}")

        self.metrics_text.append(
            "\n====================================\n"
            "EVALUACIÓN FINALIZADA\n"
            "====================================\n"
            f"Modelo: {model_name}\n"
            f"Unidad experimental: CELDA COMPLETA\n"
            f"Celdas: {len(self.feature_df)}\n"
            f"Validación cruzada: {result['cv_method']} - {result['folds']} folds\n"
            f"MAE: {result['MAE']:.6f} ppm\n"
            f"RMSE: {result['RMSE']:.6f} ppm\n"
            f"R²: {result['R2']:.6f}\n"
        )

        self.metrics_text.append("\nERROR POR CONCENTRACIÓN:\n")
        self.metrics_text.append(result["per_concentration"].to_string(index=False))

        self.plot_predictions(
            result["predictions"]["Real_ppm"].values,
            result["predictions"]["Predicho_ppm"].values,
            model_name,
        )
        self.set_status("MODELO EVALUADO", "statusModel")

    def compare_all_models(self):
        try:
            X, y = self.get_ml_xy()
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Sin dataset", str(e))
            return

        if len(X) < 4:
            QtWidgets.QMessageBox.warning(
                self, "Datos insuficientes", "Se requieren al menos 4 celdas completas."
            )
            return

        results = []
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            for name in MODEL_NAMES:
                try:
                    r = self.evaluate_model(name)
                    results.append(r)
                except Exception as e:
                    self.metrics_text.append(f"\n{name}: ERROR -> {e}")
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

        if not results:
            QtWidgets.QMessageBox.critical(self, "Error", "Ningún modelo pudo evaluarse.")
            return

        summary = pd.DataFrame([
            {
                "Modelo": r["model_name"],
                "R2": r["R2"],
                "MAE_ppm": r["MAE"],
                "RMSE_ppm": r["RMSE"],
                "CV_folds": r["folds"],
            }
            for r in results
        ])

        # Ranking principal: RMSE menor. R² queda visible como criterio complementario.
        summary = summary.sort_values(
            by=["RMSE_ppm", "MAE_ppm"], ascending=[True, True]
        ).reset_index(drop=True)
        summary.insert(0, "Ranking", np.arange(1, len(summary) + 1))

        self.model_results = results
        self.best_model_name = summary.iloc[0]["Modelo"]
        best = next(r for r in results if r["model_name"] == self.best_model_name)

        self.model = best["estimator"]
        self.model_name = best["model_name"]
        self.metrics = {k: best[k] for k in ["R2", "MAE", "RMSE", "folds"]}

        self.show_dataframe(summary)
        self.metric_r2.setText(
            "R² SCORE\n--" if np.isnan(best["R2"]) else f"R² SCORE\n{best['R2']:.4f}"
        )
        self.metric_mae.setText(f"MAE (ppm)\n{best['MAE']:.4f}")
        self.metric_rmse.setText(f"RMSE (ppm)\n{best['RMSE']:.4f}")

        self.metrics_text.append(
            "\n====================================\n"
            "COMPARACIÓN DE LOS 6 MODELOS\n"
            "====================================\n"
            + summary.to_string(index=False)
            + f"\n\nMejor resultado por RMSE: {self.best_model_name}\n"
            "IMPORTANTE: este ranking es de validación cruzada interna. "
            "La selección final debe confirmarse con celdas ciegas independientes.\n"
        )

        self.plot_predictions(
            best["predictions"]["Real_ppm"].values,
            best["predictions"]["Predicho_ppm"].values,
            best["model_name"],
        )
        self.set_status("6 MODELOS COMPARADOS", "statusModel")

    def plot_predictions(self, y_true, y_pred, model_name=""):
        self.canvas_pred.clear_plot()
        self.canvas_pred.ax.scatter(
            y_true,
            y_pred,
            s=65,
            edgecolors="white",
            linewidths=0.8,
        )

        min_val = float(min(np.min(y_true), np.min(y_pred)))
        max_val = float(max(np.max(y_true), np.max(y_pred)))
        if np.isclose(min_val, max_val):
            min_val -= 1.0
            max_val += 1.0

        self.canvas_pred.ax.plot(
            [min_val, max_val],
            [min_val, max_val],
            linestyle="--",
            linewidth=1.5,
        )
        self.canvas_pred.ax.set_title(
            f"Real vs predicho - {model_name}" if model_name else "Real vs predicho"
        )
        self.canvas_pred.ax.set_xlabel("Concentración real (ppm)")
        self.canvas_pred.ax.set_ylabel("Concentración predicha (ppm)")
        self.canvas_pred.ax.grid(True)
        self.canvas_pred.fig.tight_layout(pad=2.0)
        self.canvas_pred.draw()

    # =====================================================
    # EXPORTACION
    # =====================================================

    def build_model_package(self):
        if self.model is None:
            raise ValueError("No existe modelo entrenado/evaluado.")
        if self.feature_df is None:
            raise ValueError("No existe dataset procesado.")

        package = {
            "model": self.model,
            "model_name": self.model_name,
            "feature_columns": self.feature_columns,
            "metrics": self.metrics,
            "target": "Concentracion_ppm",
            "units": "ppm",
            "protocol": [
                "CA blanco",
                "CV blanco",
                "CA Cu",
                "CV Cu",
                "LSV 1",
                "LSV 2",
                "LSV 3",
            ],
            "roi_V": [ROI_MIN_V, ROI_MAX_V],
            "experimental_unit": "celda completa",
            "normalization": {
                "enabled": self.normalization_enabled,
                "reference_cell_id": self.reference_cell_id,
                "factors_max_abs_current": dict(self.normalization_factors),
                "method": "Cada archivo se divide por max(abs(I)) de su homólogo en la celda de referencia",
            },
            "description": (
                "Modelo de regresión SENSA para estimar concentración de Cu2+ usando "
                "características del protocolo electroquímico completo y diferencias "
                "blanco vs adición."
            ),
            "version": APP_VERSION,
        }
        return package

    def save_model(self):
        if self.model is None:
            QtWidgets.QMessageBox.warning(
                self, "Sin modelo", "Primero evalúe un modelo o compare los 6 modelos."
            )
            return

        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "Exportar modelo (.PKL)",
            "modelo_sensa_cu2_protocolo_completo.pkl",
            "Pickle Files (*.pkl)",
        )
        if not path:
            return
        if not path.lower().endswith(".pkl"):
            path += ".pkl"

        joblib.dump(self.build_model_package(), path)
        QtWidgets.QMessageBox.information(
            self, "Modelo exportado", f"Modelo .PKL exportado correctamente:\n{path}"
        )

    def save_onnx_model(self, path):
        if self.model is None:
            raise ValueError("No existe modelo entrenado/evaluado.")
        if self.feature_columns is None:
            raise ValueError("No existen columnas de características definidas.")

        n_features = len(self.feature_columns)
        tmp_payload = os.path.join(tempfile.gettempdir(), "sensa_training_onnx_payload.pkl")
        joblib.dump(
            {
                "model": self.model,
                "feature_columns": self.feature_columns,
                "model_type": self.model_name,
                "n_features": n_features,
            },
            tmp_payload,
        )

        converter_code = r'''
import sys
import joblib

try:
    from skl2onnx import convert_sklearn
    from skl2onnx.common.data_types import FloatTensorType
except Exception as e:
    print('FALTA_INSTALAR: py -m pip install skl2onnx onnx', file=sys.stderr)
    print(str(e), file=sys.stderr)
    sys.exit(10)

payload_path = sys.argv[1]
onnx_path = sys.argv[2]
payload = joblib.load(payload_path)
model = payload['model']
n_features = int(payload['n_features'])
initial_type = [('float_input', FloatTensorType([None, n_features]))]

try:
    onnx_model = convert_sklearn(model, initial_types=initial_type, target_opset=12)
    metadata = {
        'feature_columns': ','.join(payload['feature_columns']),
        'target': 'Concentracion_ppm',
        'units': 'ppm',
        'model_type': str(payload.get('model_type', 'sklearn')),
        'protocol': 'CA_blank|CV_blank|CA_Cu|CV_Cu|LSV1|LSV2|LSV3',
        'roi_V': '0.20-0.60',
    }
    for key, value in metadata.items():
        prop = onnx_model.metadata_props.add()
        prop.key = str(key)
        prop.value = str(value)
    with open(onnx_path, 'wb') as f:
        f.write(onnx_model.SerializeToString())
except Exception as e:
    print('ERROR_CONVERSION_ONNX', file=sys.stderr)
    print(str(e), file=sys.stderr)
    sys.exit(20)
'''
        code_path = os.path.join(tempfile.gettempdir(), "sensa_convert_onnx.py")
        with open(code_path, "w", encoding="utf-8") as f:
            f.write(converter_code)

        result = subprocess.run(
            [sys.executable, code_path, tmp_payload, path],
            capture_output=True,
            text=True,
        )
        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip()
            raise RuntimeError("No se pudo generar ONNX.\n\n" + detail)
        if not os.path.exists(path):
            raise RuntimeError("El proceso terminó, pero no se encontró el archivo ONNX.")

    def export_onnx_model(self):
        if self.model is None:
            QtWidgets.QMessageBox.warning(
                self, "Sin modelo", "Primero evalúe un modelo o compare los 6 modelos."
            )
            return

        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "Exportar modelo APP (.ONNX)",
            "modelo_sensa_cu2.onnx",
            "ONNX Files (*.onnx)",
        )
        if not path:
            return
        if not path.lower().endswith(".onnx"):
            path += ".onnx"

        self.btn_export_onnx.setEnabled(False)
        QtWidgets.QApplication.processEvents()
        try:
            self.save_onnx_model(path)
        except BaseException as e:
            QtWidgets.QMessageBox.critical(
                self,
                "Error al exportar ONNX",
                "No se pudo exportar este modelo a ONNX.\n\n" + str(e),
            )
            self.metrics_text.append("\nERROR ONNX:\n" + str(e))
            self.btn_export_onnx.setEnabled(True)
            return

        self.btn_export_onnx.setEnabled(True)
        QtWidgets.QMessageBox.information(
            self, "ONNX exportado", f"Modelo ONNX exportado correctamente:\n{path}"
        )

    def export_features(self):
        if self.feature_df is None:
            QtWidgets.QMessageBox.warning(
                self, "Sin dataset", "Primero procese el protocolo completo."
            )
            return

        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "Guardar dataset maestro",
            "dataset_sensa_por_celda.csv",
            "CSV Files (*.csv)",
        )
        if not path:
            return
        if not path.lower().endswith(".csv"):
            path += ".csv"

        self.feature_df.to_csv(path, index=False, encoding="utf-8-sig")
        QtWidgets.QMessageBox.information(
            self, "Dataset guardado", f"Dataset maestro guardado correctamente:\n{path}"
        )

    # =====================================================
    # UTILIDADES
    # =====================================================

    def set_status(self, text, object_name):
        self.status_label.setText(text)
        self.status_label.setObjectName(object_name)
        self.status_label.style().unpolish(self.status_label)
        self.status_label.style().polish(self.status_label)

    def clear_all(self):
        self.files = []
        self.cells = []
        self.unassigned_files = []
        self.feature_df = None
        self.model = None
        self.model_name = None
        self.metrics = None
        self.feature_columns = None
        self.model_results = None
        self.best_model_name = None
        self.normalization_enabled = False
        self.reference_cell_id = None
        self.normalization_factors = {}

        self.cell_list.clear()
        self.protocol_detail.clear()
        self.table.clear()
        self.table.setRowCount(0)
        self.table.setColumnCount(0)
        self.metrics_text.clear()
        self.canvas_curve.clear_plot()
        self.canvas_pred.clear_plot()

        self.files_card.setText("ARCHIVOS\n0")
        self.cells_card.setText("CELDAS VÁLIDAS\n0")
        self.rows_card.setText("DATASET ML\n0 celdas")
        self.metric_r2.setText("R² SCORE\n--")
        self.metric_mae.setText("MAE (ppm)\n--")
        self.metric_rmse.setText("RMSE (ppm)\n--")
        self.normalization_label.setText("NORMALIZACIÓN: NO CONFIGURADA")
        self.set_status("SIN DATASET", "statusDanger")


# =========================================================
# SPLASH
# =========================================================

class StableSplash(QtWidgets.QSplashScreen):
    def __init__(self):
        base_dir = os.path.dirname(os.path.abspath(__file__))
        candidates = [
            "sensa_training_splash_limpio_v2.png",
            "potenciostato_training_splash_limpio_v2.png",
            "biopot_training_splash_limpio_v2.png",
        ]

        image_path = None
        for name in candidates:
            candidate = os.path.join(base_dir, name)
            if os.path.exists(candidate):
                image_path = candidate
                break

        pixmap = QPixmap(image_path) if image_path else QPixmap()
        if pixmap.isNull():
            pixmap = QPixmap(760, 420)
            pixmap.fill(QtCore.Qt.darkBlue)

        pixmap = pixmap.scaled(
            760,
            420,
            QtCore.Qt.KeepAspectRatioByExpanding,
            QtCore.Qt.SmoothTransformation,
        )
        super().__init__(pixmap)
        self.setWindowFlag(QtCore.Qt.WindowStaysOnTopHint)

        self.progress = QtWidgets.QProgressBar(self)
        self.progress.setGeometry(210, 370, 340, 14)
        self.progress.setRange(0, 100)
        self.progress.setValue(0)
        self.progress.setTextVisible(False)
        self.progress.setStyleSheet("""
            QProgressBar {
                background-color: rgba(5, 20, 40, 180);
                border: 1px solid rgba(120, 220, 255, 180);
                border-radius: 7px;
            }
            QProgressBar::chunk {
                background-color: #00BFFF;
                border-radius: 7px;
            }
        """)

        self.label = QtWidgets.QLabel("Inicializando SENSA Training...", self)
        self.label.setGeometry(190, 340, 380, 24)
        self.label.setAlignment(QtCore.Qt.AlignCenter)
        self.label.setStyleSheet("""
            color: #DDF7FF;
            background-color: rgba(0, 20, 45, 140);
            border-radius: 8px;
            font-weight: bold;
        """)


# =========================================================
# MAIN
# =========================================================

def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setQuitOnLastWindowClosed(False)

    app.splash = StableSplash()
    app.window = None
    app.progress_value = 0

    def center_splash():
        screen = QtWidgets.QApplication.primaryScreen().availableGeometry()
        app.splash.move(
            screen.center().x() - app.splash.width() // 2,
            screen.center().y() - app.splash.height() // 2,
        )

    def update_progress():
        app.progress_value += 2
        app.splash.progress.setValue(app.progress_value)

        if app.progress_value == 30:
            app.splash.label.setText("Cargando interfaz gráfica...")
        elif app.progress_value == 60:
            app.splash.label.setText("Inicializando protocolo electroquímico...")
        elif app.progress_value == 86:
            app.splash.label.setText("Preparando módulos ML...")

        if app.progress_value >= 100:
            app.progress_timer.stop()
            open_main_window()

    def open_main_window():
        app.window = TrainingHMI()
        app.window.showMaximized()
        app.window.raise_()
        app.window.activateWindow()
        app.splash.finish(app.window)
        app.splash.close()
        app.setQuitOnLastWindowClosed(True)

    center_splash()
    app.splash.show()
    app.processEvents()

    app.progress_timer = QtCore.QTimer()
    app.progress_timer.timeout.connect(update_progress)
    app.progress_timer.start(60)

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
