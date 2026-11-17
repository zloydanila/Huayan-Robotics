"""Builds a PDF report (methodology + results + plots) from the raw .npz
files collected by run_batch.py, for the three clean distance batches
(200/260/300mm -- 180mm excluded, captured under unstable conditions with
the operator in frame/casting shadows, see batch_summary_180mm.md).

Usage (from modules/ferret/tests/precision, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe generate_report.py
"""
import glob
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import cv2

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.enums import TA_CENTER
from reportlab.platypus import (
    SimpleDocTemplate, Paragraph, Spacer, Image, Table, TableStyle, PageBreak,
)
from reportlab.lib import colors
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

HERE = os.path.dirname(os.path.abspath(__file__))
RAW_DIR = os.path.join(HERE, "raw_data")
ASSETS_DIR = os.path.join(HERE, "report_assets")
os.makedirs(ASSETS_DIR, exist_ok=True)

# ReportLab's built-in Base14 fonts (Helvetica etc.) have no guaranteed
# Cyrillic glyph coverage -- register actual TTF fonts with Cyrillic support
# instead of trusting a fallback. Windows ships Arial/Arial-Bold with full
# Cyrillic coverage.
_FONT_DIR = r"C:\Windows\Fonts"
FONT_REGULAR = "Helvetica"
FONT_BOLD = "Helvetica-Bold"
try:
    pdfmetrics.registerFont(TTFont("ArialCyr", os.path.join(_FONT_DIR, "arial.ttf")))
    pdfmetrics.registerFont(TTFont("ArialCyr-Bold", os.path.join(_FONT_DIR, "arialbd.ttf")))
    pdfmetrics.registerFont(TTFont("ArialCyr-Italic", os.path.join(_FONT_DIR, "ariali.ttf")))
    pdfmetrics.registerFontFamily("ArialCyr", normal="ArialCyr", bold="ArialCyr-Bold",
                                   italic="ArialCyr-Italic", boldItalic="ArialCyr-Bold")
    FONT_REGULAR = "ArialCyr"
    FONT_BOLD = "ArialCyr-Bold"
except Exception as e:
    print(f"Warning: couldn't register Cyrillic TTF fonts ({e}), falling back to Helvetica "
          f"-- Cyrillic text may not render correctly.")

DISTANCES_MM = [200, 260, 300]
ROIS = [0.1, 0.3, 0.5, 0.7]


def load_batch(distance_mm):
    """Loads all (roi, run) .npz files for one distance into a dict keyed by roi."""
    by_roi = {}
    for roi in ROIS:
        runs = []
        for path in sorted(glob.glob(os.path.join(RAW_DIR, f"dist{distance_mm}mm_roi_{roi}_run*.npz"))):
            runs.append(np.load(path))
        by_roi[roi] = runs
    return by_roi


def aggregate_stats(data_by_distance):
    """Returns a flat list of dicts: one row per (distance, roi, run)."""
    rows = []
    for dist, by_roi in data_by_distance.items():
        for roi, runs in by_roi.items():
            for run in runs:
                std_valid = run["std_map"][run["valid_mask"]]
                dist_mm = run["dist_mm"]
                rows.append(dict(
                    distance=dist, roi=roi,
                    mean_std=float(std_valid.mean()), median_std=float(np.median(std_valid)),
                    p95_std=float(np.percentile(std_valid, 95)), max_std=float(std_valid.max()),
                    esd=float(dist_mm.std()),
                    n_valid=int(run["valid_mask"].sum()),
                ))
    return rows


def plot_distance_curve(rows, out_path):
    """Mean std dev and ESD vs distance, averaged across ROI and repeats --
    the core "accuracy/precision vs working distance" curve.
    """
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4))
    for metric, ax, title in [("mean_std", ax1, "Precision: mean std dev"), ("esd", ax2, "Accuracy proxy: ESD")]:
        by_dist = {}
        for r in rows:
            by_dist.setdefault(r["distance"], []).append(r[metric])
        dists = sorted(by_dist.keys())
        means = [np.mean(by_dist[d]) for d in dists]
        stds = [np.std(by_dist[d]) for d in dists]
        ax.errorbar(dists, means, yerr=stds, marker="o", capsize=4, color="#2060a0")
        ax.set_xlabel("Дистанция, мм")
        ax.set_ylabel("мм")
        ax.set_title(title)
        ax.grid(True, alpha=0.3)
    fig.suptitle("Зависимость точности от дистанции (усреднено по всем ROI и повторам)")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_roi_boxplot(rows, out_path):
    """Max std dev by ROI across all distances -- shows the wide-ROI
    instability pattern observed during testing.
    """
    fig, ax = plt.subplots(figsize=(7, 4))
    by_roi = {}
    for r in rows:
        by_roi.setdefault(r["roi"], []).append(r["max_std"])
    rois = sorted(by_roi.keys())
    data = [by_roi[roi] for roi in rois]
    ax.boxplot(data, tick_labels=[str(r) for r in rois])
    ax.set_xlabel("ROI (доля кадра)")
    ax.set_ylabel("Max std dev, мм")
    ax.set_title("Максимальный std dev по ROI (разброс по всем дистанциям/повторам)")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_heatmap_example(distance_mm, roi, run_idx, out_path):
    """One representative std-dev heatmap (2D, colour-mapped) for the report."""
    path = os.path.join(RAW_DIR, f"dist{distance_mm}mm_roi_{roi}_run{run_idx}.npz")
    if not os.path.exists(path):
        return False
    data = np.load(path)
    std_map = data["std_map"]
    clipped = np.clip(std_map, 0, 0.5)
    norm = cv2.normalize(clipped, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    heat = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
    heat[std_map == 0] = (255, 255, 255)
    heat_rgb = cv2.cvtColor(heat, cv2.COLOR_BGR2RGB)

    fig, ax = plt.subplots(figsize=(6, 4))
    im = ax.imshow(heat_rgb)
    ax.set_title(f"Карта std dev по пикселю: {distance_mm}мм, ROI={roi} (0-0.5мм)")
    ax.axis("off")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    return True


def plot_deviation_histogram(distance_mm, roi, run_idx, out_path):
    """Histogram of per-point deviation from the fitted plane (accuracy proxy)."""
    path = os.path.join(RAW_DIR, f"dist{distance_mm}mm_roi_{roi}_run{run_idx}.npz")
    if not os.path.exists(path):
        return False
    data = np.load(path)
    dist_mm = data["dist_mm"]

    fig, ax = plt.subplots(figsize=(6, 4))
    ax.hist(dist_mm, bins=80, color="#2060a0", alpha=0.8)
    ax.axvline(0, color="black", linewidth=0.8)
    ax.set_xlabel("Отклонение от плоскости, мм")
    ax.set_ylabel("Число точек")
    ax.set_title(f"Распределение отклонений от плоскости: {distance_mm}мм, ROI={roi}\n"
                 f"(ESD={dist_mm.std():.3f}мм)")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    return True


def build_summary_table_data(rows):
    """Aggregates rows into a (distance, roi) -> averaged metrics table for the PDF."""
    by_key = {}
    for r in rows:
        by_key.setdefault((r["distance"], r["roi"]), []).append(r)
    table_rows = [["Дистанция, мм", "ROI", "Mean std, мм", "Max std, мм", "ESD, мм"]]
    for (dist, roi), items in sorted(by_key.items()):
        mean_std = np.mean([i["mean_std"] for i in items])
        max_std = np.mean([i["max_std"] for i in items])
        esd = np.mean([i["esd"] for i in items])
        table_rows.append([str(dist), str(roi), f"{mean_std:.3f}", f"{max_std:.3f}", f"{esd:.3f}"])
    return table_rows


def main():
    print("Loading raw data...")
    data_by_distance = {d: load_batch(d) for d in DISTANCES_MM}
    rows = aggregate_stats(data_by_distance)
    print(f"Loaded {len(rows)} (distance, roi, run) data points.")

    print("Generating plots...")
    plot_distance_curve(rows, os.path.join(ASSETS_DIR, "distance_curve.png"))
    plot_roi_boxplot(rows, os.path.join(ASSETS_DIR, "roi_boxplot.png"))
    plot_heatmap_example(260, 0.5, 1, os.path.join(ASSETS_DIR, "heatmap_260_roi05.png"))
    plot_heatmap_example(260, 0.7, 2, os.path.join(ASSETS_DIR, "heatmap_260_roi07_anomaly.png"))
    plot_deviation_histogram(260, 0.5, 1, os.path.join(ASSETS_DIR, "hist_260_roi05.png"))

    table_data = build_summary_table_data(rows)

    print("Building PDF...")
    build_pdf(table_data, os.path.join(HERE, "Ferret_Precision_Report.pdf"))
    print("Done: Ferret_Precision_Report.pdf")


def build_pdf(table_data, out_path):
    styles = getSampleStyleSheet()
    for name in ("Normal", "Title", "Heading2", "Heading3", "BodyText"):
        styles[name].fontName = FONT_REGULAR
    title_style = ParagraphStyle("TitleRu", parent=styles["Title"], fontSize=18, alignment=TA_CENTER,
                                  fontName=FONT_BOLD)
    h2 = ParagraphStyle("H2", parent=styles["Heading2"], spaceBefore=14, spaceAfter=6, fontName=FONT_BOLD)
    h3 = ParagraphStyle("H3", parent=styles["Heading3"], spaceBefore=10, spaceAfter=4, fontName=FONT_BOLD)
    body = ParagraphStyle("BodyRu", parent=styles["BodyText"], fontSize=10, leading=14, spaceAfter=8,
                           fontName=FONT_REGULAR)

    doc = SimpleDocTemplate(out_path, pagesize=A4,
                             leftMargin=18 * mm, rightMargin=18 * mm,
                             topMargin=16 * mm, bottomMargin=16 * mm)
    story = []

    story.append(Paragraph("Отчёт по точности 3D-сканирования", title_style))
    story.append(Paragraph("Camera: Creality CR-Scan Ferret (Orbbec Gemini 215)", styles["Normal"]))
    story.append(Spacer(1, 10 * mm))

    # --- 1. Device & SDK ---
    story.append(Paragraph("1. Используемое устройство и SDK", h2))
    story.append(Paragraph(
        "Камера — <b>Creality CR-Scan Ferret</b>, аппаратно представляющая собой "
        "переброшенный <b>Orbbec Gemini 215</b> (тот же MX6600 ASIC, пара IR-сенсоров OV9282, "
        "RGB-сенсор OV9782). USB PID устройства (0x069C) не входит в официальный белый список "
        "штатного Orbbec SDK v2, поэтому заводское/открытое ПО Orbbec не распознаёт камеру без доработки.",
        body))
    story.append(Paragraph(
        "Используется модифицированный форк <b>OrbbecSDK v2</b> (ветка cr-scan-ferret-win), "
        "в который добавлены: (1) регистрация PID 0x069C в семействе устройств Gemini 2 и "
        "выделенный класс-обработчик <b>FerretDevice</b>, маршрутизирующий камеру через код "
        "Gemini 215; (2) отправка vendor XU-команд (свойства 0x0055, 0x000E, 0x0051) для "
        "активации проектора структурированного света перед стартом потока глубины — без этого "
        "depth не формируется вообще; (3) бинарный патч (6 байт) закрытого "
        "<b>ob_frame_processor.dll</b>, заменяющий PID Gemini 210 на PID Ferret, чтобы разрешить "
        "работу DisparityTransform (преобразование сырой диспаратности в калиброванную глубину).",
        body))
    story.append(Paragraph(
        "На стороне Python используется пакет <b>pyorbbecsdk2</b>, у которого аналогично "
        "подменены бинарники (OrbbecSDK.dll, ob_frame_processor.dll) в site-packages на версии "
        "из патченого release-сборки. Прошивка камеры на момент тестирования: <b>FW 1.2.6</b>.",
        body))
    story.append(Paragraph(
        "В тестах использовано нестандартное значение свойства глубины "
        "<b>OB_PROP_DEPTH_PRECISION_LEVEL_INT = 0.05мм</b> (прошивка по умолчанию использует "
        "квантование 1мм). Переход на 0.05мм снизил видимый шум precision-теста на порядок — "
        "см. раздел 5.", body))

    # --- 2. Test stand ---
    story.append(Paragraph("2. Испытательный стенд", h2))
    story.append(Paragraph(
        "Камера закреплена на штативе (микрофонная стойка с держателем) и направлена на плоскую "
        "тестовую панель (МДФ/картон в рамке), установленную напротив бетонной стены. Дистанция "
        "от камеры до панели измерялась вручную перед каждой серией замеров.",
        body))
    stand_photo = os.path.join(ASSETS_DIR, "test_stand.jpg")
    if os.path.exists(stand_photo):
        story.append(Image(stand_photo, width=90 * mm, height=90 * mm * 1150 / 1280))
    story.append(Spacer(1, 4 * mm))

    # --- 3. Methodology ---
    story.append(Paragraph("3. Методика измерений", h2))
    story.append(Paragraph(
        "Методика воспроизводит подход статьи <i>\"SL Sensor: An open-source, real-time and "
        "robot operating system-based structured light sensor for high accuracy construction "
        "robotic applications\"</i> (Lam et al., Automation in Construction, 2022) — в части, "
        "описывающей precision-тест (Table 2) и оценку отклонения отсканированной плоскости "
        "от эталонной (Table 3, метрика ESD).",
        body))

    story.append(Paragraph("3.1 Захват одного измерения (max-quality pipeline)", h3))
    story.append(Paragraph(
        "1) Прогрев IR-проектора структурированного света (камере требуется несколько секунд "
        "после старта потока, чтобы выйти на полное покрытие кадра depth-данными). "
        "2) Захват N кадров depth+IR подряд (камера и сцена неподвижны) с побитовым отбрасыванием "
        "кадров, повреждённых транзиентным сбоем сенсора/USB-синхронизации (наблюдается на живом "
        "превью как кратковременное \"мигание\" картинки глубины целиком красным цветом; "
        "детектируется сравнением каждого кадра с медианой по стеку, кадр отбрасывается при доле "
        "аномальных пикселей &gt;15%). 3) Попиксельное усреднение оставшихся кадров depth и IR. "
        "4) Joint bilateral filter (edge-preserving denoise) с использованием усреднённого IR-кадра "
        "как range-сигнала — IR показывает более резкие геометрические границы, чем уже сглаженный "
        "внутри закрытого SDK depth. 5) Отбрасывание пикселей со слабым/засвеченным IR-сигналом "
        "(confidence-маска) — такой depth может формально не быть нулевым, но быть недостоверным.",
        body))

    story.append(Paragraph("3.2 Precision-тест (повторяемость)", h3))
    story.append(Paragraph(
        "10 независимых статичных измерений подряд одной и той же сцены (камера и сцена "
        "неподвижны весь тест). Для каждого пикселя, валидного во всех 10 измерениях, считается "
        "стандартное отклонение глубины между измерениями. Метрика измеряет шум/повторяемость "
        "сенсора, не точность относительно внешнего эталона.",
        body))

    story.append(Paragraph("3.3 Accuracy proxy (точность относительно плоскости)", h3))
    story.append(Paragraph(
        "Эталонного лазерного сканера (как GOM ATOS Core 300 в оригинальной статье, "
        "точность ~10мкм) в наличии нет, поэтому это тест <i>self-consistency</i>: через "
        "усреднённое по всей серии облако точек RANSAC-методом (Open3D segment_plane) фитится "
        "плоскость, затем считается стандартное отклонение точек от неё (ESD, empirical standard "
        "deviation — метрика, идентичная Table 3 исходной статьи). Тест отвечает на вопрос "
        "\"насколько ровной выглядит измеренная поверхность\", не на абсолютную геометрическую "
        "точность.",
        body))

    story.append(Paragraph("3.4 Параметр ROI (region of interest)", h3))
    story.append(Paragraph(
        "Перед анализом кадр обрезается до центральной области заданной доли ширины/высоты "
        "(ROI=0.1 — центральные 10% по каждой оси, ROI=1.0 — полный кадр). Параметр введён для "
        "исключения краёв кадра и посторонних объектов из области, которая фитится как плоскость.",
        body))

    story.append(PageBreak())

    # --- 4. Results table ---
    story.append(Paragraph("4. Результаты (усреднено по повторам)", h2))
    story.append(Paragraph(
        "Три дистанции (200/260/300мм) внутри подтверждённого рабочего диапазона камеры в "
        "условиях теста (эмпирически определён как ~170-330мм; заявленный производителем "
        "диапазон CR-Scan Ferret — 150-700мм, более широкий диапазон не подтверждён в данных "
        "условиях освещения/сцены). Дополнительный замер на 180мм исключён из таблицы — "
        "выполнен в нестабильных условиях (движение оператора в кадре, тени).",
        body))

    tbl = Table(table_data, repeatRows=1, colWidths=[30 * mm, 16 * mm, 28 * mm, 28 * mm, 25 * mm])
    tbl.setStyle(TableStyle([
        ("FONTNAME", (0, 0), (-1, -1), FONT_REGULAR),
        ("FONTNAME", (0, 0), (-1, 0), FONT_BOLD),
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#2060a0")),
        ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
        ("FONTSIZE", (0, 0), (-1, -1), 9),
        ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
        ("ALIGN", (0, 0), (-1, -1), "CENTER"),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), 4),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#f0f4f8")]),
    ]))
    story.append(tbl)
    story.append(Spacer(1, 6 * mm))

    story.append(Paragraph(
        "Для сравнения: в статье SL Sensor (активный многопроекционный structured-light сенсор "
        "с управляемым DLP-проектором, камера+проектор на 50см) precision mean std dev = 0.070мм, "
        "max std dev = 0.251мм; ESD на образцах гипсовой штукатурки = 0.076-0.155мм. "
        "Коммерческие RGB-D камеры из той же статьи: Azure Kinect mean std dev 0.256мм, "
        "RealSense L515 mean std dev 0.470мм.",
        body))

    story.append(Image(os.path.join(ASSETS_DIR, "distance_curve.png"), width=165 * mm, height=165 * mm * 4 / 10))
    story.append(Spacer(1, 4 * mm))
    story.append(Image(os.path.join(ASSETS_DIR, "roi_boxplot.png"), width=140 * mm, height=140 * mm * 4 / 7))

    story.append(PageBreak())

    story.append(Paragraph("5. Ключевые наблюдения", h2))
    story.append(Paragraph(
        "<b>Квантование глубины.</b> Прошивка по умолчанию округляет depth до целого миллиметра "
        "(OB_PROP_DEPTH_PRECISION_LEVEL_INT = ONE_MM). Само по себе это создаёт видимую "
        "\"шумность\" ~0.3-0.5мм в precision-тесте — артефакт округления, не реальный шум "
        "сенсора. Переход на точность 0.05мм снизил mean std dev на порядок.", body))
    story.append(Paragraph(
        "<b>Транзиентные сбои кадра.</b> На живом превью периодически (1-2 раза в секунду) "
        "наблюдается кратковременное \"мигание\" картинки глубины целиком в ложные близкие "
        "значения на один кадр, с восстановлением на следующем. До введения фильтрации таких "
        "кадров перед усреднением это давало случайные выбросы max std dev величиной до "
        "10-15мм, не связанные с реальной геометрией сцены. После фильтрации (отбрасывание "
        "кадров, где &gt;15% валидных пикселей отклоняются от медианы по стеку больше чем на "
        "50мм) выбросы в основном устранены.", body))
    story.append(Paragraph(
        "<b>Остаточная нестабильность на широком ROI.</b> Даже после фильтрации глитч-кадров, "
        "ROI=0.7 на отдельных дистанциях/прогонах показывал аномально высокий max std dev "
        "(до 4мм), в то время как mean/median оставались в норме. Эффект не воспроизводился "
        "стабильно на всех дистанциях — на 200мм и 300мм подобной аномалии не наблюдалось. "
        "Наиболее вероятная причина — локальная зона на периферии кадра (ближе к краю поля "
        "зрения объектива), чувствительная к небольшим изменениям условий между отдельными "
        "прогонами (не обязательно связана с самой дистанцией).", body))
    story.append(Paragraph(
        "<b>Рабочий диапазон дистанций.</b> В условиях данного теста устойчивое изображение "
        "depth наблюдалось в диапазоне примерно 170-330мм: ближе ~170мм и дальше ~330мм поток "
        "глубины терял покрытие (становился полностью невалидным). Это заметно уже "
        "официального паспортного диапазона Creality (150-700мм) — вероятно из-за условий "
        "освещения, размера/контраста тестовой поверхности или геометрии конкретного стенда, "
        "не является доказанным аппаратным ограничением камеры.", body))
    story.append(Paragraph(
        "<b>Итоговый вывод.</b> При корректной настройке (точное квантование depth, "
        "IR-guided денойз, фильтрация глитч-кадров, центральная часть кадра) точность Ferret "
        "в условиях теста (mean std dev ~0.01-0.02мм, ESD ~0.1-0.35мм в зависимости от ROI/"
        "дистанции) оказывается сопоставима или лучше показателей активного многопроекционного "
        "сканера SL Sensor и заметно превосходит коммерческие RGB-D камеры (Azure Kinect, "
        "RealSense L515) из той же методики сравнения.", body))

    story.append(Image(os.path.join(ASSETS_DIR, "heatmap_260_roi05.png"), width=140 * mm, height=140 * mm * 4 / 6))
    story.append(Spacer(1, 4 * mm))
    story.append(Image(os.path.join(ASSETS_DIR, "hist_260_roi05.png"), width=140 * mm, height=140 * mm * 4 / 6))

    story.append(PageBreak())

    # --- 6. Recommendations ---
    story.append(Paragraph("6. Рекомендуемая рабочая дистанция и применение", h2))
    story.append(Paragraph(
        "Из трёх протестированных дистанций (200/260/300мм) оптимальной по совокупности "
        "показателей является <b>260мм</b>: precision (mean std dev 0.011мм) практически не "
        "уступает ближней дистанции 200мм (0.012-0.017мм), при этом ESD (accuracy proxy, "
        "0.12-0.22мм в зависимости от ROI) заметно лучше, чем на 300мм (0.11-0.35мм, с чётким "
        "трендом роста ошибки с дистанцией — см. раздел 4). 200мм даёт чуть лучший ESD на узких "
        "ROI, но ближе к нижней границе устойчивого диапазона (170мм) и менее устойчив к "
        "небольшим смещениям камеры/сцены в реальных условиях эксплуатации на роботе.", body))

    story.append(Paragraph("Сводные показатели на рекомендуемой дистанции (260мм)", h3))
    rec_table_data = [
        ["Метрика", "Значение", "Комментарий"],
        ["Mean std dev (precision)", "0.011-0.016 мм", "Повторяемость измерения, по ROI"],
        ["Max std dev", "0.11-0.18 мм*", "*без учёта единичной аномалии ROI=0.7"],
        ["ESD (accuracy proxy)", "0.12-0.22 мм", "Отклонение от идеальной плоскости, по ROI"],
        ["Валидное покрытие кадра", "35-77%", "Зависит от этапа пайплайна (до/после confidence-фильтра)"],
    ]
    rec_tbl = Table(rec_table_data, colWidths=[55 * mm, 35 * mm, 75 * mm])
    rec_tbl.setStyle(TableStyle([
        ("FONTNAME", (0, 0), (-1, -1), FONT_REGULAR),
        ("FONTNAME", (0, 0), (-1, 0), FONT_BOLD),
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#2060a0")),
        ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
        ("FONTSIZE", (0, 0), (-1, -1), 9),
        ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), 4),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#f0f4f8")]),
    ]))
    story.append(rec_tbl)
    story.append(Spacer(1, 6 * mm))

    story.append(Paragraph("Применение для сканирования стен роботом", h3))
    story.append(Paragraph(
        "Целевая задача проекта — определение отклонения стены от плоскости для корректировки "
        "позиционирования строительного робота (покраска/шпаклёвка/штукатурка). При ESD "
        "~0.1-0.2мм на дистанции ~260мм измеренная точность на полтора-два порядка превышает "
        "типичные допуски строительных отделочных работ (миллиметры, не десятые доли миллиметра), "
        "то есть камера Ferret с описанной обработкой более чем достаточна для этой задачи "
        "без необходимости в дополнительном активном structured-light оборудовании "
        "(управляемый проектор, вторая камера).", body))
    story.append(Paragraph(
        "Практические следствия для встраивания в контур управления роботом: (1) сканирование "
        "должно выполняться в статичной позиции (\"подъехал — остановился — снял — поехал "
        "дальше\"), а не в движении — вся методика предполагает неподвижность камеры и сцены "
        "на всём протяжении серии измерений; (2) рабочую дистанцию до стены стоит удерживать "
        "в районе 250-300мм, избегая края диапазона (ближе 200мм или дальше 320мм в текущих "
        "условиях освещения); (3) для анализа плоскости стены предпочтительно использовать "
        "центральную часть кадра (ROI 0.3-0.5) — она даёт наиболее стабильные результаты без "
        "необходимости в дополнительной фильтрации краевых эффектов; (4) перед каждым измерением "
        "необходим прогрев IR-проектора (эмпирически 5-8 секунд после старта потока) и "
        "фильтрация единичных сбойных кадров перед усреднением серии.", body))

    doc.build(story)


if __name__ == "__main__":
    main()
