#pragma once
#include <QWidget>
#include <QMap>
#include <QSet>
#include <functional>

namespace console
{
struct Route
{
    QStringList pubs,subs,ports;
    QMap<QString,QString> publishers,subscribers;
    QSet<QString> observed,matched;
    quint64 bytes=0;
    int packets=0;
};

class RouteView final : public QWidget
{
  public:
    explicit RouteView(QWidget* parent=nullptr);
    void setRoutes(const QMap<QString,Route>& routes,const QString& focus);
    std::function<void(QString)> selected;
  protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
  private:
    QMap<QString,Route> routes_;
    QMap<QString,QRectF> bounds_;
    QString focus_;
};
}
