#include "camera_manager.h"
#include "config_path.h"

Camera_Manager::Camera_Manager(QObject *parent)
    : QObject(parent)
{
    process_ = new QProcess(this);

    process_->setProcessChannelMode(QProcess::MergedChannels);  // read all: stdout stderr
    connect(process_, &QProcess::readyRead, this, [=]()
    {
        emit newLog(QString::fromLocal8Bit(process_->readAll()));
    });
}

void Camera_Manager::startCamera()
{
    if(process_->state() != QProcess::NotRunning)
    {
        return;
    }

    // T265 chỉ cho 1 tiến trình mở: không chạy pose_camera khi final_ver_cam.py đang giữ camera
    if (QProcess::execute("pgrep", QStringList() << "-f" << "final_ver_cam.py") == 0)
    {
        emit newLog("[CANH BAO] final_ver_cam.py (Camera Detect) dang giu T265 -> dung Person Tracker truoc khi Start Camera.");
        return;
    }

    QString program = "bash";
    QStringList arguments;

    arguments << "-c"
              << src_ros + " && "
                 + src_ws + " && " + camera_run;

    process_->start(program, arguments);

    if (!process_->waitForStarted())
    {
        return;
    }
}

void Camera_Manager::stopCamera()
{
    if(process_->state() != QProcess::NotRunning)
    {
        process_->terminate();

        if(!process_->waitForFinished(3000))
        {
            process_->kill();
        }
    }

    QProcess::execute(
        "pkill",
        QStringList()
            << "-f"
            << "pose_camera");
}

