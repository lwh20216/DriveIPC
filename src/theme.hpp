#pragma once

#include <QApplication>
#include <QPalette>

namespace console
{
inline void applyTheme(QApplication& app)
{
    app.setStyle("Fusion");
    auto palette=app.palette();
    palette.setColor(QPalette::Window,QColor("#111a27"));
    palette.setColor(QPalette::Base,QColor("#0e1825"));
    palette.setColor(QPalette::Button,QColor("#1b2a3d"));
    for (const auto role:{QPalette::ButtonText,QPalette::Text,QPalette::WindowText})
        palette.setColor(role,QColor("#d8e5f4"));
    palette.setColor(QPalette::Highlight,QColor("#21647e"));
    palette.setColor(QPalette::HighlightedText,QColor("#e9fcff"));
    app.setPalette(palette);
    app.setStyleSheet(R"qt(
QWidget { color:#d8e5f4; background:#111a27; font-size:13px; selection-background-color:#20546a; selection-color:#f0fcff; }
QMainWindow,QMenuBar,QToolBar { background:#0c1420; border:none; }
QMainWindow::separator,QSplitter::handle { width:6px; height:6px; background:#080f19; }
QMainWindow::separator:hover,QSplitter::handle:hover { background:#39bbd8; }
QLabel { background:transparent; }
QLabel#brand { font-size:17px; font-weight:bold; color:#62dafa; padding-right:9px; }
QLabel#status { background:#173733; color:#65e0bb; padding:5px 12px; border-radius:11px; }
QLabel[badge="true"] { background:#1a3146; color:#8cdbf5; padding:2px 5px; border-radius:4px; font-family:"DejaVu Sans Mono"; font-size:11px; }
QLabel[muted="true"] { color:#97adc4; }
QWidget[card="true"] { background:#1b293a; border-radius:5px; }
QLabel[value="true"] { color:#9de6fb; font-weight:600; }
QLabel[screen="true"] { background:#09121e; color:#829bb2; border:1px solid #233245; border-radius:5px; }
QLabel[mono="true"], QTableView, QPlainTextEdit { font-family:"DejaVu Sans Mono"; font-size:12px; }
QPushButton,QToolButton,QComboBox,QSpinBox,QLineEdit { background:#1b2a3d; border:1px solid #304359; border-radius:5px; padding:4px 9px; }
QToolButton#scenePicker { color:#89e4ff; background:#153446; border-radius:12px; padding:5px 17px 5px 12px; }
QComboBox { padding-right:21px; }
QComboBox::drop-down { width:18px; }
QSpinBox { padding-right:18px; }
QPushButton:hover,QToolButton:hover,QComboBox:hover,QLineEdit:focus,QSpinBox:focus { background:#243c52; border-color:#448aad; }
QPushButton[layer="true"] { padding:3px 7px; font-size:12px; }
QPushButton:checked { background:#153d50; color:#77e3ff; border-color:#296580; }
QPushButton:pressed { background:#305776; }
QPushButton:disabled,QToolButton:disabled,QComboBox:disabled,QCheckBox:disabled { color:#667d95; border-color:#243243; background:#15202f; }
QPushButton#primary:enabled { background:#46cce5; border-color:#4cd9ef; color:#071c28; font-weight:bold; }
QPushButton#primary:hover { background:#76deed; }
QPushButton#stop:enabled { color:#ff9094; border-color:#753f4f; }
QTabWidget::pane { border:1px solid #26374c; }
QTabBar::tab { background:#131e2d; color:#98aec6; padding:6px 12px; border-bottom:2px solid #233247; }
QTabBar::tab:hover { color:#d9f6ff; }
QTabBar::tab:selected { background:#1a2c3e; color:#75dcf9; border-bottom:2px solid #45cce7; }
QPlainTextEdit,QTableView,QListWidget,QComboBox QAbstractItemView { background:#0e1825; alternate-background-color:#142031; gridline-color:#233346; border:1px solid #26374b; }
QTableView::item { padding:0 3px; }
QTableView::item:selected,QListWidget::item:selected { background:#20465f; color:#e0faff; }
QDockWidget::title { background:#1b293b; color:#dcecff; padding:6px 9px; font-weight:bold; }
QHeaderView::section,QTableCornerButton::section { background:#203145; color:#b8cde2; padding:5px 4px; border:0; border-right:1px solid #2b4056; }
QProgressBar { background:#152638; color:#effaff; text-align:center; border:1px solid #2a4051; border-radius:3px; }
QProgressBar::chunk { background:#196879; }
QScrollBar { background:#111d2b; margin:0; }
QScrollBar:vertical { width:10px; }
QScrollBar:horizontal { height:10px; }
QScrollBar::handle { background:#3b536b; border-radius:4px; min-height:20px; min-width:20px; }
QScrollBar::handle:hover { background:#577e9a; }
QScrollBar::sub-line,QScrollBar::add-line { width:0; height:0; }
QScrollBar::add-page,QScrollBar::sub-page { background:transparent; }
QSlider::groove:horizontal { height:5px; background:#293c52; border-radius:2px; }
QSlider::sub-page:horizontal { background:#3bc1dc; border-radius:2px; }
QSlider::handle:horizontal { background:#a2f0ff; width:13px; margin:-4px 0; border-radius:6px; }
QCheckBox { spacing:6px; }
QMenu,QToolTip { background:#192638; color:#dcebf8; border:1px solid #344b63; padding:4px; }
QMenu::item { padding:6px 24px; }
QMenu::item:selected,QMenuBar::item:selected { background:#22526a; }
QMenu::separator { height:1px; background:#334559; margin:4px; }
)qt");
}
}
