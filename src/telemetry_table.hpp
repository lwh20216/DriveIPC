#pragma once

#include <QWidget>
#include <memory>

namespace console
{
class RawTelemetry final : public QWidget
{
  public:
    explicit RawTelemetry(const QList<QPair<QString,QString>>& sources, QWidget* parent = nullptr);
    ~RawTelemetry();
    void refresh(const QString& folder, bool active);
  private:
    class View;
    std::unique_ptr<View> view_;
};
} // namespace console
