// SPDX-License-Identifier: MIT
// Developer: the diagnostic switches in one place (core/dev_options.h) -- the shadow trackers that run beside Pimax's
// engines and log both, the controller tracker's input dump (pibridge-ctrlbench --dump), the fusers' IMU logs, the
// head shadow's take, and a recording of the tracking cameras from the running session's broker (pibridge-cam
// record). The switches apply at the next session start; the camera recording starts and stops at once.
#pragma once

#include <QWidget>

class QLabel;
class QLineEdit;
class QPushButton;
class QTimer;
class QVBoxLayout;

namespace pibridge::ui {
class Toggle;
}

namespace pibridge::app {

class Conf;
class IoSessionControl;

class DeveloperPage : public QWidget {
    Q_OBJECT
public:
    DeveloperPage(Conf& conf, IoSessionControl& direct, QWidget* parent = nullptr);
    ~DeveloperPage() override;

protected:
    void showEvent(QShowEvent* e) override;
    void hideEvent(QHideEvent* e) override;

private:
    Conf& conf_;
    IoSessionControl& direct_;
    bool loading_ = false;
    QLineEdit* dir_ = nullptr;
    QLabel* free_ = nullptr;
    QLabel* note_ = nullptr;
    pibridge::ui::Toggle* ctrlShadow_ = nullptr;
    pibridge::ui::Toggle* ctrlDump_ = nullptr;
    pibridge::ui::Toggle* ctrlImuLog_ = nullptr;
    pibridge::ui::Toggle* headShadow_ = nullptr;
    pibridge::ui::Toggle* headTake_ = nullptr;
    pibridge::ui::Toggle* camZlib_ = nullptr;
    QPushButton* camButton_ = nullptr;
    QLabel* camStatus_ = nullptr;
    QVBoxLayout* files_ = nullptr;
    QTimer* timer_ = nullptr;

    void load();
    void save(const char* key, const QString& value);
    void chooseDir();
    void toggleCameras();
    void refresh();
    QString dir() const;
    QString brokerSocket() const;
};

} // namespace pibridge::app
