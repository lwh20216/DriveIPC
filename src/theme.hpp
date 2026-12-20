#pragma once

#include <QApplication>
#include <QPainter>
#include <QPalette>
#include <QWidget>

namespace console
{
struct Palette
{
    inline static const QColor paper="#ffffff", canvas="#f8f9fb", grid="#e0e3ea", line="#dcdce2",
        text="#1d1d1f", muted="#6e6e73", weak="#86868b", blue="#007aff", selection="#e6f0ff",
        camera="#1763a5", track="#087253", radar="#b62552", fused="#7143a4", cluster="#536378",
        amber="#a35206", warning="#b52c21", fov{0,122,255,15}, peak="#d97706", ok="#34c759", alarmFill="#ffd9d6";
    inline static const QColor points[]{cluster,camera,"#006b86",track,"#80720a",amber};
};

inline void tint(QWidget* label,const QColor& color)
{
    auto p=label->palette();
    if (p.color(QPalette::WindowText)==color) return;
    p.setColor(QPalette::WindowText,color);
    label->setPalette(p);
}

inline void applyTheme(QApplication& app)
{
    app.setStyle("Fusion");
    auto palette=app.palette();
    palette.setColor(QPalette::Window,QColor("#f2f2f5"));
    palette.setColor(QPalette::Base,Palette::paper);
    palette.setColor(QPalette::Button,QColor("#f5f5f7"));
    for (auto role:{QPalette::ButtonText,QPalette::Text,QPalette::WindowText})
    {
        palette.setColor(role,Palette::text);
        palette.setColor(QPalette::Disabled,role,Palette::weak);
    }
    palette.setColor(QPalette::Highlight,Palette::selection);
    palette.setColor(QPalette::HighlightedText,Palette::text);
    app.setPalette(palette);
    app.setStyleSheet(R"qt(
QWidget { font-size:13px; }
QMainWindow,QMenuBar,QToolBar,QDialog { background:#f2f2f5; border:0; }
QToolBar { border-bottom:1px solid #dcdce2; }
QMainWindow::separator,QSplitter::handle { width:5px; height:5px; background:#f2f2f5; }
QMainWindow::separator:hover,QSplitter::handle:hover { background:#dcdce2; }
QDockWidget::title { background:white; padding:7px 10px; font-weight:600; border:1px solid #e0e0e6; border-radius:8px; }
QWidget[panel="true"],QTableView,QPlainTextEdit,QListWidget,QComboBox QAbstractItemView {
 background:white; alternate-background-color:#f8f9fb; gridline-color:#e0e3ea; border:1px solid #e0e0e6; border-radius:8px; }
QScrollArea,QScrollArea > QWidget > QWidget,QTabWidget::pane { background:white; border:0; }
QLabel#brand { font-size:17px; font-weight:bold; padding-right:9px; }
QLabel#status,QLabel[badge="true"] { background:#f2f2f5; padding:2px 6px; border-radius:8px; }
QLabel#status { background:white; padding:4px 10px; border:1px solid #dcdce2; }
QLabel[muted="true"] { color:#6e6e73; }
QWidget[card="true"] { background:#f8f9fb; border-radius:7px; }
QLabel[value="true"] { font-weight:600; }
QLabel[mono="true"],QTableView,QPlainTextEdit,QLabel[badge="true"] { font-family:"DejaVu Sans Mono"; font-size:12px; }
QPushButton,QToolButton,QLineEdit { background:white; border:1px solid #dcdce2; border-radius:6px; padding:4px 9px; }
QToolButton#scenePicker { border-radius:12px; padding:5px 19px 5px 12px; }
QComboBox,QSpinBox { min-height:27px; }
QPushButton:hover,QToolButton:hover,QPushButton:pressed { background:#f5f5f7; border-color:#b9bac1; }
QPushButton[layer="true"] { padding:3px 7px; font-size:12px; border-radius:11px; color:#86868b; }
QPushButton:checked { color:#1d1d1f; border-color:#aeb1bb; }
QPushButton:disabled,QToolButton:disabled { background:#f5f5f7; color:#86868b; }
QPushButton#primary:enabled { background:#007aff; border-color:#007aff; color:white; font-weight:bold; }
QPushButton#stop:enabled { color:#b52c21; border-color:#ff3b30; }
QTabBar { background:#e8e8ed; border-radius:8px; }
QTabBar::tab { background:transparent; color:#55555b; padding:4px 12px; margin:2px; border-radius:6px; }
QTabBar::tab:selected { background:white; color:#1d1d1f; }
QTableView::item { padding:0 3px; }
QTableView::item:selected,QListWidget::item:selected,QMenu::item:selected,QMenuBar::item:selected { background:#e6f0ff; color:#1d1d1f; }
QTableView::item:selected:first { border-left:2px solid #007aff; padding-left:1px; }
QHeaderView::section,QTableCornerButton::section { background:#f5f5f7; padding:5px 4px; border:0; border-right:1px solid #e0e0e6; }
QProgressBar { background:white; text-align:center; border:1px solid #dcdce2; border-radius:3px; }
QProgressBar::chunk,QSlider::sub-page:horizontal { background:#007aff; border-radius:2px; }
QScrollBar { background:#f5f5f7; margin:0; }
QScrollBar:vertical { width:8px; }
QScrollBar:horizontal { height:8px; }
QScrollBar::handle { background:#c4c5cb; border-radius:4px; min-height:20px; min-width:20px; }
QScrollBar::handle:hover { background:#a7a8ae; }
QScrollBar::sub-line,QScrollBar::add-line { width:0; height:0; }
QScrollBar::add-page,QScrollBar::sub-page { background:transparent; }
QSlider::groove:horizontal { height:5px; background:#dcdce2; border-radius:2px; }
QSlider::handle:horizontal { background:white; border:1px solid #bebfc6; width:14px; margin:-5px 0; border-radius:7px; }
QMenu,QToolTip { background:white; color:#1d1d1f; border:1px solid #dcdce2; padding:4px; }
QMenu::item { padding:6px 24px; }
QMenu::separator { height:1px; background:#dcdce2; margin:4px; }
)qt");
}
}
