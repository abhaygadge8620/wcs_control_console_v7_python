from __future__ import annotations

from wcs_hmi.config import AppConfig


def build_stylesheet(cfg: AppConfig) -> str:
    night = cfg.ui.theme.lower().strip() != "day"
    bg = "#0b0f14" if night else "#f6f7f9"
    fg = "#f2f4f7" if night else "#111418"
    panel = "#111a24" if night else "#ffffff"
    border = "#2a3a4e" if night else "#c9d2dc"
    danger = "#b00020"
    warn = "#f1c40f"
    ok = "#2ecc71"
    accent = "#2d89ef"

    return f"""
    QWidget {{
        background: {bg};
        color: {fg};
        font-family: Segoe UI, Arial;
        font-size: {cfg.ui.font_point_size}pt;
    }}

    QGroupBox {{
        border: 2px solid {border};
        border-radius: 10px;
        margin-top: 10px;
        padding: 10px;
        background: {panel};
    }}
    QGroupBox::title {{
        subcontrol-origin: margin;
        subcontrol-position: top left;
        padding: 0 6px;
        font-weight: 700;
    }}

    QPushButton {{
        border: 2px solid {border};
        border-radius: 10px;
        padding: 6px 10px;
        font-size: {max(6, cfg.ui.font_point_size - 2)}pt;
        font-weight: 700;
        background: {panel};
    }}
    QPushButton:disabled {{
        color: #7a8899;
        border-color: #3a495f;
        background: #10151d;
    }}
    QPushButton:hover {{
        border-color: {accent};
    }}
    QPushButton:checked {{
        background: {accent};
        border-color: {accent};
        color: #f8fbff;
    }}

    QPushButton#danger {{
        background: {danger};
        border-color: {danger};
        color: white;
    }}
    QPushButton#danger:disabled {{
        background: #4c1520;
        border-color: #4c1520;
        color: #e0b9c1;
    }}

    QPushButton#ok {{
        background: {ok};
        border-color: {ok};
        color: #06120b;
    }}

    QPushButton#warn {{
        background: {warn};
        border-color: {warn};
        color: #1b1b1b;
    }}

    QLabel#title {{
        font-size: {cfg.ui.font_point_size + 6}pt;
        font-weight: 800;
    }}
    QLabel#mono {{
        font-family: Consolas, Menlo, monospace;
        font-size: {cfg.ui.font_point_size - 2}pt;
    }}
    QLabel#clock {{
        font-family: Consolas, Menlo, monospace;
        font-size: {cfg.ui.font_point_size + 1}pt;
        font-weight: 900;
        color: {fg};
        background: {panel};
        border: 2px solid {border};
        border-radius: 10px;
        padding: 6px 12px;
    }}
    QWidget#status_field {{
        background: {panel};
        border: 2px solid {border};
        border-radius: 10px;
    }}
    QLabel#status_field_title {{
        font-size: {max(7, cfg.ui.font_point_size - 2)}pt;
        font-weight: 800;
        color: #94a3b8;
    }}
    QLabel#status_field_value {{
        font-family: Consolas, Menlo, monospace;
        font-size: {max(7, cfg.ui.font_point_size - 1)}pt;
        font-weight: 900;
    }}

    QDoubleSpinBox {{
        font-size: {cfg.ui.font_point_size}pt;
        padding: 4px 8px;
        border-radius: 10px;
        border: 2px solid {border};
        background: {panel};
    }}

    QPlainTextEdit {{
        border: 2px solid {border};
        border-radius: 10px;
        padding: 8px;
        background: {panel};
        font-family: Consolas, Menlo, monospace;
        font-size: {max(6, cfg.ui.font_point_size - 2)}pt;
    }}

    QStatusBar#main_status_bar {{
        background: {panel};
        border-top: 3px solid {accent};
        padding: 8px 10px;
        min-height: 56px;
    }}
    QStatusBar#main_status_bar::item {{
        border: none;
        background: transparent;
    }}

    QWidget#bearing_gauge {{
        background: #091018;
        border: 2px solid {border};
        border-radius: 0px;
    }}
    QToolButton#section_toggle {{
        border: 2px solid {border};
        border-radius: 10px;
        padding: 8px 12px;
        background: {panel};
        font-size: {max(7, cfg.ui.font_point_size - 1)}pt;
        font-weight: 800;
        text-align: left;
    }}
    QToolButton#section_toggle:hover {{
        border-color: {accent};
    }}
    QTabWidget::pane {{
        border: 2px solid {border};
        border-radius: 10px;
        padding: 6px;
    }}
    QTabBar::tab {{
        padding: 6px 10px;
        border: 2px solid {border};
        border-bottom: none;
        border-top-left-radius: 10px;
        border-top-right-radius: 10px;
        background: {panel};
        font-weight: 700;
    }}
    QTabBar::tab:selected {{
        border-color: {accent};
    }}

    QPushButton[flash="true"] {{
        border-color: #2ecc71;
        background: #0b3b22;
    }}
    """
