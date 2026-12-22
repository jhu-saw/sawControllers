// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2025 Johns Hopkins University

// Authors: Zihan Chen, Anton Deguet, Ugur Tumerdem
// Created on: 2013-02-20

#ifndef _mtsPIDQtWidget_h
#define _mtsPIDQtWidget_h

#include <cisstCommon/cmnUnits.h>
#include <cisstMultiTask/mtsComponent.h>
#include <cisstParameterTypes/prmStateJoint.h>
#include <cisstParameterTypes/prmConfigurationJoint.h>
#include <cisstParameterTypes/prmPositionJointSet.h>
#include <EigenQt/Plot2DWidget.h>
#include <EigenQt/VectorWidget.h>

#include <QCheckBox>
#include <QLabel>
#include <QSpinBox>
#include <QMouseEvent>
#include <QPushButton>

#include <sawControllers/mtsPIDConfiguration.h>
#include <sawControllers/sawControllersQtExport.h>

class CISST_EXPORT mtsClickableQLabel : public QLabel {
    Q_OBJECT;

public:
    mtsClickableQLabel(const QString &text) : QLabel(text), enabled(true) {}

protected:
    void mouseReleaseEvent(QMouseEvent * event) override {
        if(event->button() == Qt::LeftButton) {
            event->accept();
            enabled = !enabled;
            emit clicked(enabled);
            QFont label_font = this->font();
            label_font.setStrikeOut(!enabled);
            setFont(label_font);
        }
    }

signals:
    void clicked(bool enabled);

private:
    bool enabled = true;
};

class CISST_EXPORT mtsPIDQtWidget: public QWidget, public mtsComponent
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG);

public:
    mtsPIDQtWidget(const std::string & componentName, unsigned int numberOfAxis,
                   double periodInSeconds = 50.0 * cmn_ms);
    mtsPIDQtWidget(const mtsComponentConstructorNameAndUInt &arg);
    ~mtsPIDQtWidget(){}

    void Configure(const std::string & filename = "") override;
    void Startup(void) override;
    void Cleanup(void) override;

protected:
    void Init(void);
    void GetConfiguration(void);
    virtual void closeEvent(QCloseEvent * event) override;

signals:
    void SignalEnable(bool enable);
    void SignalUseSetpointV(bool use);

private slots:
    //! slot enable/disable mtsPID controller
    void SlotEnable(bool toggle);
    void SlotEnabledJointsChanged(void);
    void SlotEnableMeasuredSetpointCheck(bool toggle);
    void SlotEnforcePositionLimits(bool toggle);
    void SlotConfigurationChanged(void);
    //! slot send setpoint pos when input changed
    void SlotPositionChanged(void);
    //! slot reset setpoint pos to measured pos
    void SlotMaintainPosition(void);
    //! slot to save
    void SlotSave(void);
    //! slot to select which axis to plot
    void SlotPlotIndex(int newAxis);
    //! slot to change Enable Checkbox
    void SlotEnabledEventHandler(bool enable);
    void SlotEnableDirectControl(bool toggle);

    void SlotUseSetpointV(bool use);
    void SlotSetpointVUsedEventHandler(bool use);

    //! timer event to update GUI
    void timerEvent(QTimerEvent * event) override;

private:
    //! setup PID controller GUI
    void setupUi(void);
    void samplePlot(void);
    int TimerPeriodInMilliseconds;
    static constexpr int PlotSamplePeriodInMilliseconds = 10;
    int DisplayTimerId = 0;
    int PlotTimerId = 0;

    void ErrorEventHandler(const mtsMessage & message);
    void EnabledEventHandler(const bool & enable);
    void SetpointVUsedEventHandler(const bool & use);

protected:

    struct ControllerPIDStruct {
        mtsFunctionVoid  reset_controller;
        mtsFunctionWrite enable;
        mtsFunctionWrite enable_joints;
        mtsFunctionRead  joints_enabled;
        mtsFunctionWrite use_setpoint_v;
        mtsFunctionRead  setpoint_v_used;
        mtsFunctionWrite enable_measured_setpoint_check;
        mtsFunctionRead  measured_setpoint_check_enabled;
        mtsFunctionWrite enforce_position_limits;
        mtsFunctionRead  position_limits_enforced;
        mtsFunctionRead  configuration;
        mtsFunctionRead  configuration_js;
        mtsFunctionWrite configure;
        mtsFunctionWrite servo_jp;
        mtsFunctionRead  measured_js;
        mtsFunctionRead  setpoint_js;
        mtsFunctionRead error_state_measured_js;

        mtsPIDConfiguration m_configuration;
        prmConfigurationJoint m_configuration_js;
        prmStateJoint m_measured_js;
        prmStateJoint m_setpoint_js;
        prmStateJoint m_error_state;
    } PID;

private:
    bool DirectControl;

    //! SetPosition
    Eigen::ArrayX<bool> JointsEnabled;
    Eigen::VectorXd SetpointPosition;
    prmPositionJointSet SetpointPositionParam;
    Eigen::VectorXd UnitFactor;

    size_t m_number_of_joints;

    // GUI: Commands
    QCheckBox * QCBEnableDirectControl;
    QCheckBox * QCBEnable;
    QCheckBox * QCBEnableMeasuredSetpointCheck;
    QCheckBox * QCBEnforcePositionLimits;
    QCheckBox * QCBUseSetpointV;
    QPushButton * QPBMaintainPosition;
    QPushButton * QPBSave;
    EigenQt::VectorEditor * QVWJointsEnabled;
    EigenQt::VectorEditor * QVWSetpointPosition;
    EigenQt::VectorView * QVRMeasuredPosition;
    EigenQt::VectorView * QVWSetpointEffort;
    EigenQt::VectorView * QVRMeasuredEffort;
    EigenQt::VectorEditor * QVWPGain;
    EigenQt::VectorEditor * QVWDGain;
    EigenQt::VectorEditor * QVWIGain;
    EigenQt::VectorEditor * QVWDeadband;
    EigenQt::VectorEditor * QVWCutoff;

    // GUI: plot
    EigenQt::Plot2DWidget * QVPlot;
    EigenQt::Plot2D::Signal * signal_measured_p;
    EigenQt::Plot2D::Signal * signal_setpoint_p;
    EigenQt::Plot2D::Signal * signal_measured_v;
    EigenQt::Plot2D::Signal * signal_setpoint_v;
    EigenQt::Plot2D::Signal * signal_measured_f;
    EigenQt::Plot2D::Signal * signal_setpoint_f;
    EigenQt::Plot2D::Signal * signal_disturbance;
    QSpinBox * QSBPlotIndex;
    int PlotIndex;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsPIDQtWidget);

#endif // _mtsPIDQtWidget_h
