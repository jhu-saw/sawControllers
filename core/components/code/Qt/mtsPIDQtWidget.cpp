// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2025 Johns Hopkins University

// Authors: Zihan Chen, Anton Deguet
// Created on: 2013-02-20

// system include
#include <iostream>

// Qt include
#include <QMessageBox>
#include <QGridLayout>
#include <QLabel>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGroupBox>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QFileDialog>
#include <QTimerEvent>

// cisst
#include <cisstMultiTask/mtsInterfaceRequired.h>
#include <cisstCommon/cmnConstants.h>
#include <cisstCommon/cmnUnits.h>

#include <sawControllers/mtsPIDQtWidget.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsPIDQtWidget, mtsComponent, mtsComponentConstructorNameAndUInt)

mtsPIDQtWidget::mtsPIDQtWidget(const std::string & componentName,
                               unsigned int numberOfAxis,
                               double periodInSeconds):
    mtsComponent(componentName),
    TimerPeriodInMilliseconds(periodInSeconds * 1000), // Qt timer are in milliseconds
    m_number_of_joints(numberOfAxis)
{
    Init();
}


mtsPIDQtWidget::mtsPIDQtWidget(const mtsComponentConstructorNameAndUInt & arg):
    mtsComponent(arg.Name),
    TimerPeriodInMilliseconds(50),
    m_number_of_joints(arg.Arg)
{
    Init();
}


void mtsPIDQtWidget::Init(void)
{
    this->AddTag("UI");

    PID.m_measured_js.Position() = Eigen::VectorXd::Zero(m_number_of_joints);
    PID.m_measured_js.Velocity() = Eigen::VectorXd::Zero(m_number_of_joints);
    PID.m_measured_js.Effort() = Eigen::VectorXd::Zero(m_number_of_joints);
    PID.m_setpoint_js.Position() = Eigen::VectorXd::Zero(m_number_of_joints);
    PID.m_setpoint_js.Velocity() = Eigen::VectorXd::Zero(0);
    PID.m_setpoint_js.Effort() = Eigen::VectorXd::Zero(m_number_of_joints);
    PID.m_error_state.Position() = Eigen::VectorXd::Zero(m_number_of_joints);
    PID.m_error_state.Velocity() = Eigen::VectorXd::Zero(m_number_of_joints);
    PID.m_error_state.Effort() = Eigen::VectorXd::Zero(m_number_of_joints);

    SetpointPosition = Eigen::VectorXd::Zero(m_number_of_joints);
    UnitFactor = Eigen::VectorXd::Zero(m_number_of_joints);

    DirectControl = false;
    PlotIndex = 0;

    // Setup cisst interface
    mtsInterfaceRequired * interfaceRequired = AddInterfaceRequired("Controller");
    if (interfaceRequired) {
        interfaceRequired->AddFunction("reset_controller", PID.reset_controller);
        interfaceRequired->AddFunction("enable", PID.enable);
        interfaceRequired->AddFunction("enable_joints", PID.enable_joints);
        interfaceRequired->AddFunction("joints_enabled", PID.joints_enabled);
        interfaceRequired->AddFunction("use_setpoint_v", PID.use_setpoint_v);
        interfaceRequired->AddFunction("setpoint_v_used", PID.setpoint_v_used);
        interfaceRequired->AddFunction("enable_measured_setpoint_check", PID.enable_measured_setpoint_check);
        interfaceRequired->AddFunction("measured_setpoint_check_enabled", PID.measured_setpoint_check_enabled);
        interfaceRequired->AddFunction("enforce_position_limits", PID.enforce_position_limits);
        interfaceRequired->AddFunction("position_limits_enforced", PID.position_limits_enforced);
        interfaceRequired->AddFunction("configuration", PID.configuration);
        interfaceRequired->AddFunction("configuration_js", PID.configuration_js);
        interfaceRequired->AddFunction("configure", PID.configure);
        interfaceRequired->AddFunction("servo_jp", PID.servo_jp);
        interfaceRequired->AddFunction("measured_js", PID.measured_js);
        interfaceRequired->AddFunction("setpoint_js", PID.setpoint_js);
        interfaceRequired->AddFunction("error_state/measured_js", PID.error_state_measured_js);
        // Events
        interfaceRequired->AddEventHandlerWrite(&mtsPIDQtWidget::ErrorEventHandler, this, "error");
        interfaceRequired->AddEventHandlerWrite(&mtsPIDQtWidget::EnabledEventHandler, this, "enabled");
        interfaceRequired->AddEventHandlerWrite(&mtsPIDQtWidget::SetpointVUsedEventHandler, this, "setpoint_v_used");
    }
    setupUi();
    DisplayTimerId = startTimer(TimerPeriodInMilliseconds);
    PlotTimerId = startTimer(PlotSamplePeriodInMilliseconds, Qt::PreciseTimer);
}


void mtsPIDQtWidget::GetConfiguration(void)
{
    // get configuration
    mtsExecutionResult result = PID.configuration(PID.m_configuration);
    if (!result) {
        this->Logger()->error("GetConfiguration: Robot interface isn't connected properly, unable to get PID configuration.  Function call returned: {}", result);
        return;
    }

    // convert to vectors
    Eigen::VectorXd pg(m_number_of_joints);
    Eigen::VectorXd ig(m_number_of_joints);
    Eigen::VectorXd dg(m_number_of_joints);
    Eigen::VectorXd db(m_number_of_joints);
    Eigen::VectorXd co(m_number_of_joints);
    size_t index = 0;
    for (const auto & v : PID.m_configuration) {
        pg(index) = v.p_gain;
        ig(index) = v.i_gain;
        dg(index) = v.d_gain;
        db(index) = v.p_deadband;
        co(index) = v.v_low_pass_cutoff;
        ++index;
    }
    // update widgets
    QVWPGain->setValue(pg);
    QVWIGain->setValue(ig);
    QVWDGain->setValue(dg);
    QVWDeadband->setValue(db);
    QVWCutoff->setValue(co);
}


void mtsPIDQtWidget::Configure(const std::string & filename)
{
    this->Logger()->debug("Configure: {}", filename);
}


void mtsPIDQtWidget::Startup(void)
{
    this->Logger()->debug("mtsPIDQtWidget::Startup");
    // get joint state just to compute conversion factors
    GetConfiguration();
    mtsExecutionResult result = PID.configuration_js(PID.m_configuration_js);
    if (!result) {
        this->Logger()->error("Startup: Robot interface isn't connected properly, unable to get joint type.  Function call returned: {}", result);
        UnitFactor.setZero();
    } else {
        // set unitFactor;
        cmnJointTypeToFactor(PID.m_configuration_js.Type(), 1.0 / cmn_mm, cmn180_PI, UnitFactor);
    }

    // get other configuration from PID
    bool flag;
    PID.setpoint_v_used(flag);
    QCBUseSetpointV->setChecked(flag);

    // Show the GUI
    if (!parent()) {
        show();
    }
}


void mtsPIDQtWidget::Cleanup(void)
{
    this->hide();
    this->Logger()->debug("mtsPIDQtWidget::Cleanup");
}


void mtsPIDQtWidget::closeEvent(QCloseEvent * event)
{
    int answer = QMessageBox::warning(this, tr("mtsPIDQtWidget"),
                                      tr("Do you really want to quit this application?"),
                                      QMessageBox::No | QMessageBox::Yes);
    if (answer == QMessageBox::Yes) {
        event->accept();
        QCoreApplication::exit();
    } else {
        event->ignore();
    }
}


void mtsPIDQtWidget::SlotEnable(bool toggle)
{
    PID.enable(toggle);
}


void mtsPIDQtWidget::SlotEnabledJointsChanged(void)
{
    Eigen::ArrayX<bool> enable(m_number_of_joints, false);
    QVWJointsEnabled->readValues(enable);
    PID.enable_joints(enable);
}


void mtsPIDQtWidget::SlotEnableMeasuredSetpointCheck(bool toggle)
{
    PID.enable_measured_setpoint_check(toggle);
}


void mtsPIDQtWidget::SlotEnforcePositionLimits(bool toggle)
{
    PID.enforce_position_limits(toggle);
}


void mtsPIDQtWidget::SlotPositionChanged(void)
{
    SetpointPosition.setZero();
    QVWSetpointPosition->readValues(SetpointPosition);
    SetpointPositionParam.SetGoal(SetpointPosition);
    SetpointPositionParam.Goal() = SetpointPositionParam.Goal().cwiseQuotient(UnitFactor);
    PID.servo_jp(SetpointPositionParam);
}


void mtsPIDQtWidget::SlotConfigurationChanged(void)
{
    // make sure we have the latest configuration
    PID.configuration(PID.m_configuration);
    // get values from GUI
    Eigen::VectorXd pg(m_number_of_joints);
    QVWPGain->readValues(pg);
    Eigen::VectorXd dg(m_number_of_joints);
    QVWDGain->readValues(dg);
    Eigen::VectorXd ig(m_number_of_joints);
    QVWIGain->readValues(ig);
    Eigen::VectorXd db(m_number_of_joints);
    QVWDeadband->readValues(db);
    Eigen::VectorXd co(m_number_of_joints);
    QVWCutoff->readValues(co);
    // copy to configuration
    size_t index = 0;
    for (auto & v : PID.m_configuration) {
        v.p_gain = pg(index);
        v.i_gain = ig(index);
        v.d_gain = dg(index);
        v.p_deadband = db(index);
        v.v_low_pass_cutoff = co(index);
        ++index;
    }
    // set
    PID.configure(PID.m_configuration);
}


void mtsPIDQtWidget::SlotMaintainPosition(void)
{
    // reset setpoint position
    QVWSetpointPosition->setValue(PID.m_measured_js.Position());
    SlotPositionChanged();
}


void mtsPIDQtWidget::SlotSave(void)
{
    QString filename
        = QFileDialog::getSaveFileName(this,
                                       "Save PID configuration",
                                       QDir::currentPath(),
                                       "sawControllersPID JSON (sawControllersPID*.json)");
    if (!filename.isNull()) {
        // save
        std::string message;
        std::string actualFile = filename.toStdString();
        try {
            std::ofstream rawFile;
            rawFile.open(actualFile);
            if (rawFile.is_open()) {
                Json::Value jsonValue;
                cmnDataJSON<mtsPIDConfiguration>::SerializeText(PID.m_configuration, jsonValue);
                rawFile << jsonValue;
                rawFile.close();
                message = "Configuration saved to:\n" + actualFile;
            } else {
                message = "Failed to open:\n" + actualFile;
            }
        } catch (const std::runtime_error & e) {
            message = "Failed to save configuration to:\n" +  actualFile
                + "\nException:\n" + e.what();
        }
        // confirmation message
        QMessageBox * msgBox = new QMessageBox(this);
        msgBox->setAttribute(Qt::WA_DeleteOnClose);
        msgBox->setStandardButtons(QMessageBox::Ok);
        msgBox->setWindowTitle("Information");
        msgBox->setText(message.c_str());
        msgBox->setModal(true);
        msgBox->show();
    }
}


void mtsPIDQtWidget::SlotPlotIndex(int newAxis)
{
    PlotIndex = newAxis;
    QVPlot->setContinuousExpandYResetSlot();
}


void mtsPIDQtWidget::SlotEnabledEventHandler(bool enable)
{
    QCBEnable->setChecked(enable);
}


void mtsPIDQtWidget::SlotEnableDirectControl(bool toggle)
{
    if (toggle) {
        int answer = QMessageBox::warning(this, tr("mtsPIDQtWidget"),
                                          tr("In direct control mode you can potentially harm your robot.\nAre you sure you want to continue?"),
                                          QMessageBox::No | QMessageBox::Yes);
        if (answer == QMessageBox::No) {
            toggle = false;
        }
    }
    QCBEnableDirectControl->setChecked(toggle);
    DirectControl = toggle;
    QVWJointsEnabled->setEnabled(toggle);
    QVWSetpointPosition->setEnabled(toggle);
    QVWPGain->setEnabled(toggle);
    QVWDGain->setEnabled(toggle);
    QVWIGain->setEnabled(toggle);
    QVWDeadband->setEnabled(toggle);
    QVWCutoff->setEnabled(toggle);
    QCBEnable->setEnabled(toggle);
    QCBEnableMeasuredSetpointCheck->setEnabled(toggle);
    QCBEnforcePositionLimits->setEnabled(toggle);
    QCBUseSetpointV->setEnabled(toggle);
    QPBMaintainPosition->setEnabled(toggle);
    QPBSave->setEnabled(toggle);
}


void mtsPIDQtWidget::SlotUseSetpointV(bool use)
{
    PID.use_setpoint_v(use);
}


void mtsPIDQtWidget::SlotSetpointVUsedEventHandler(bool use)
{
    QCBUseSetpointV->setChecked(use);
}


void mtsPIDQtWidget::samplePlot(void)
{
    // Sample independently of the slower GUI repaint timer.
    const mtsExecutionResult measuredResult = PID.measured_js(PID.m_measured_js);
    const mtsExecutionResult setpointResult = PID.setpoint_js(PID.m_setpoint_js);
    const mtsExecutionResult errorResult = PID.error_state_measured_js(PID.m_error_state);
    if (m_number_of_joints == 0) {
        return;
    }
    if (measuredResult) {
        PID.m_measured_js.Position() = PID.m_measured_js.Position().cwiseProduct(UnitFactor);
        PID.m_measured_js.Velocity() = PID.m_measured_js.Velocity().cwiseProduct(UnitFactor);
        signal_measured_p->appendPoint(Eigen::Vector2d(PID.m_measured_js.Timestamp(),
            PID.m_measured_js.Position()(PlotIndex)));
        signal_measured_v->appendPoint(Eigen::Vector2d(PID.m_measured_js.Timestamp(),
            PID.m_measured_js.Velocity()(PlotIndex)));
        // Negate effort to plot in the same direction as the setpoint.
        signal_measured_f->appendPoint(Eigen::Vector2d(PID.m_measured_js.Timestamp(),
            -PID.m_measured_js.Effort()(PlotIndex)));
    }
    if (setpointResult) {
        PID.m_setpoint_js.Position() = PID.m_setpoint_js.Position().cwiseProduct(UnitFactor);
        const bool has_setpoint_v = (PID.m_setpoint_js.Position().size() == PID.m_setpoint_js.Velocity().size());
        if (has_setpoint_v) {
            PID.m_setpoint_js.Velocity() = PID.m_setpoint_js.Velocity().cwiseProduct(UnitFactor);
        }
        signal_setpoint_p->appendPoint(Eigen::Vector2d(PID.m_setpoint_js.Timestamp(),
            PID.m_setpoint_js.Position()(PlotIndex)));
        signal_setpoint_v->appendPoint(Eigen::Vector2d(PID.m_setpoint_js.Timestamp(),
            has_setpoint_v ? PID.m_setpoint_js.Velocity()(PlotIndex) : 0.0));
        signal_setpoint_f->appendPoint(Eigen::Vector2d(PID.m_setpoint_js.Timestamp(),
            -PID.m_setpoint_js.Effort()(PlotIndex)));
    }
    if (errorResult) {
        signal_disturbance->appendPoint(Eigen::Vector2d(PID.m_error_state.Timestamp(),
            -PID.m_error_state.Position()(PlotIndex)));
    }
}


void mtsPIDQtWidget::timerEvent(QTimerEvent * event)
{
    if (event->timerId() == PlotTimerId) {
        samplePlot();
        return;
    }
    if (event->timerId() != DisplayTimerId) {
        QWidget::timerEvent(event);
        return;
    }

    // make sure we should update the display
    if (this->isHidden()) {
        return;
    }

    PID.joints_enabled(JointsEnabled);
    bool measuredSetpointCheckEnabled = false;
    PID.measured_setpoint_check_enabled(measuredSetpointCheckEnabled);
    bool positionLimitsEnforced = false;
    PID.position_limits_enforced(positionLimitsEnforced);

    // update GUI
    QVWJointsEnabled->setValue(JointsEnabled);
    QVRMeasuredPosition->setValue(PID.m_measured_js.Position());
    QVRMeasuredEffort->setValue(PID.m_measured_js.Effort());
    QCBEnableMeasuredSetpointCheck->setChecked(measuredSetpointCheckEnabled);
    QCBEnforcePositionLimits->setChecked(positionLimitsEnforced);

    // display requested joint positions when we are not trying to set it using GUI
    if (!DirectControl) {
        QVWSetpointPosition->setValue(PID.m_setpoint_js.Position());
        QVWSetpointEffort->setValue(PID.m_setpoint_js.Effort());
    }

    // update plot graphics
    QVPlot->update();
}


void mtsPIDQtWidget::setupUi(void)
{
    QFont font;
    font.setBold(true);
    font.setPointSize(12);

    const double maximum = 30000.0;

    QGridLayout * gridLayout = new QGridLayout();
    gridLayout->setSpacing(1);

    int row = 0;

    QLabel * jointsEnabledLabel = new QLabel("Joints enabled");
    jointsEnabledLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(jointsEnabledLabel, row, 0);
    QVWJointsEnabled = new EigenQt::VectorEditor();
    gridLayout->addWidget(QVWJointsEnabled, row, 1);
    row++;

    QLabel * measuredPosLabel = new QLabel("Measured position (deg)");
    measuredPosLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(measuredPosLabel, row, 0);
    QVRMeasuredPosition = new EigenQt::VectorView();
    QVRMeasuredPosition->setPrecision(3);
    gridLayout->addWidget(QVRMeasuredPosition, row, 1);
    row++;

    QLabel * setpointPosLabel = new QLabel("Setpoint position (deg)");
    setpointPosLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(setpointPosLabel, row, 0);
    QVWSetpointPosition = new EigenQt::VectorEditor(EigenQt::VectorEditor::SpinBox);
    QVWSetpointPosition->setStep(0.1);
    QVWSetpointPosition->setRange(-360.0, 360.0);
    gridLayout->addWidget(QVWSetpointPosition, row, 1);
    row++;

    QLabel * measuredEffortLabel = new QLabel("Measured effort (Nm)");
    measuredEffortLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(measuredEffortLabel, row, 0);
    QVRMeasuredEffort = new EigenQt::VectorView();
    QVRMeasuredEffort->setPrecision(3);
    gridLayout->addWidget(QVRMeasuredEffort, row, 1);
    row++;

    QLabel * setpointEffortLabel = new QLabel("Setpoint effort (Nm)");
    setpointEffortLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(setpointEffortLabel, row, 0);
    QVWSetpointEffort = new EigenQt::VectorView();
    QVWSetpointEffort->setPrecision(3);
    gridLayout->addWidget(QVWSetpointEffort, row, 1);
    row++;

    QLabel * pLabel = new QLabel("PGain");
    pLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(pLabel);
    QVWPGain = new EigenQt::VectorEditor(EigenQt::VectorEditor::SpinBox);
    QVWPGain->setStep(0.01);
    QVWPGain->setPrecision(3);
    QVWPGain->setRange(-maximum, maximum);
    gridLayout->addWidget(QVWPGain, row, 1);
    row++;

    QLabel * dLabel = new QLabel("DGain");
    dLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(dLabel);
    QVWDGain = new EigenQt::VectorEditor(EigenQt::VectorEditor::SpinBox);
    QVWDGain->setStep(0.01);
    QVWDGain->setPrecision(3);
    QVWDGain->setRange(-maximum, maximum);
    gridLayout->addWidget(QVWDGain, row, 1);
    row++;

    QLabel * iLabel = new QLabel("IGain");
    iLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(iLabel);
    QVWIGain = new EigenQt::VectorEditor(EigenQt::VectorEditor::SpinBox);
    QVWIGain->setStep(0.001);
    QVWIGain->setPrecision(5);
    QVWIGain->setRange(-maximum, maximum);
    gridLayout->addWidget(QVWIGain, row, 1);
    row++;

    QLabel * dbLabel = new QLabel("Deadband");
    dbLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(dbLabel);
    QVWDeadband = new EigenQt::VectorEditor(EigenQt::VectorEditor::SpinBox);
    QVWDeadband->setStep(0.001);
    QVWDeadband->setPrecision(5);
    QVWDeadband->setRange(-maximum, maximum);
    gridLayout->addWidget(QVWDeadband, row, 1);
    row++;

    QLabel * cLabel = new QLabel("Cutoff");
    cLabel->setAlignment(Qt::AlignRight);
    gridLayout->addWidget(cLabel);
    QVWCutoff = new EigenQt::VectorEditor(EigenQt::VectorEditor::SpinBox);
    QVWCutoff->setStep(0.000001);
    QVWCutoff->setPrecision(7);
    QVWCutoff->setRange(-maximum, maximum);
    gridLayout->addWidget(QVWCutoff, row, 1);
    row++;

    // plot
    QHBoxLayout * plotLayout = new QHBoxLayout;
    // plot control
    QVBoxLayout * plotButtonsLayout = new QVBoxLayout;
    // - pick axis to display
    QLabel * plotIndexLabel = new QLabel("Index");
    plotButtonsLayout->addWidget(plotIndexLabel);
    QSBPlotIndex = new QSpinBox();
    QSBPlotIndex->setRange(0, (m_number_of_joints > 0) ? (m_number_of_joints - 1) : 0);
    plotButtonsLayout->addWidget(QSBPlotIndex);
    // legend
    mtsClickableQLabel * label;
    QPalette palette;
    palette.setColor(QPalette::Window, Qt::black);
    // --
    label = new mtsClickableQLabel("Measured position");
    label->setAutoFillBackground(true);
    palette.setColor(QPalette::WindowText, Qt::red);
    label->setPalette(palette);
    plotButtonsLayout->addWidget(label);
    connect(label, &mtsClickableQLabel::clicked, this, [this](bool enabled){ signal_measured_p->setVisible(enabled); });
    // --
    label = new mtsClickableQLabel("Setpoint position");
    label->setAutoFillBackground(true);
    palette.setColor(QPalette::WindowText, Qt::green);
    label->setPalette(palette);
    plotButtonsLayout->addWidget(label);
    connect(label, &mtsClickableQLabel::clicked, this, [this](bool enabled){ signal_setpoint_p->setVisible(enabled); });
    // --
    label = new mtsClickableQLabel("Measured velocity");
    label->setAutoFillBackground(true);
    palette.setColor(QPalette::WindowText, QColor(static_cast<int>(0.7 * 255), 0, 0));
    label->setPalette(palette);
    plotButtonsLayout->addWidget(label);
    connect(label, &mtsClickableQLabel::clicked, this, [this](bool enabled){ signal_measured_v->setVisible(enabled); });
    // --
    label = new mtsClickableQLabel("Setpoint velocity");
    label->setAutoFillBackground(true);
    palette.setColor(QPalette::WindowText, QColor(0, static_cast<int>(0.7 * 255), 0));
    label->setPalette(palette);
    plotButtonsLayout->addWidget(label);
    connect(label, &mtsClickableQLabel::clicked, this, [this](bool enabled){ signal_setpoint_v->setVisible(enabled); });
    // --
    label = new mtsClickableQLabel("Measured effort");
    label->setAutoFillBackground(true);
    palette.setColor(QPalette::WindowText, Qt::cyan);
    label->setPalette(palette);
    plotButtonsLayout->addWidget(label);
    connect(label, &mtsClickableQLabel::clicked, this, [this](bool enabled){ signal_measured_f->setVisible(enabled); });
    // --
    label = new mtsClickableQLabel("Setpoint effort");
    label->setAutoFillBackground(true);
    palette.setColor(QPalette::WindowText, Qt::white);
    label->setPalette(palette);
    plotButtonsLayout->addWidget(label);
    connect(label, &mtsClickableQLabel::clicked, this, [this](bool enabled){ signal_setpoint_f->setVisible(enabled); });
    // --
    label = new mtsClickableQLabel("Disturbance");
    label->setAutoFillBackground(true);
    palette.setColor(QPalette::WindowText, Qt::magenta);
    label->setPalette(palette);
    plotButtonsLayout->addWidget(label);
    connect(label, &mtsClickableQLabel::clicked, this, [this](bool enabled){ signal_disturbance->setVisible(enabled); });
    // --
    plotButtonsLayout->addStretch();
    plotLayout->addLayout(plotButtonsLayout);

    // plotting area
    QVPlot = new EigenQt::Plot2DWidget();
    // Keep approximately one minute at the plot sampling rate, while showing
    // the latest ten seconds. GUI controls still update at their own period.
    QVPlot->setHistoryDuration(60.0, 1000.0 / PlotSamplePeriodInMilliseconds);
    QVPlot->setLiveWindowDuration(10.0);

    EigenQt::Plot2D::Scale * scalePosition = QVPlot->addScale("positions");
    signal_measured_p = scalePosition->addSignal("measured");
    signal_measured_p->setColor(Eigen::Vector3d(1.0, 0.0, 0.0));
    signal_setpoint_p = scalePosition->addSignal("setpoint");
    signal_setpoint_p->setColor(Eigen::Vector3d(0.0, 1.0, 0.0));

    EigenQt::Plot2D::Scale * scaleVelocity = QVPlot->addScale("velocities");
    signal_measured_v = scaleVelocity->addSignal("measured");
    signal_measured_v->setColor(Eigen::Vector3d(0.7, 0.0, 0.0));
    signal_setpoint_v = scaleVelocity->addSignal("setpoint");
    signal_setpoint_v->setColor(Eigen::Vector3d(0.0, 0.7, 0.0));

    EigenQt::Plot2D::Scale * scaleEffort = QVPlot->addScale("efforts");
    signal_measured_f = scaleEffort->addSignal("-measured");
    signal_measured_f->setColor(Eigen::Vector3d(0.0, 1.0, 1.0));
    signal_setpoint_f = scaleEffort->addSignal("-setpoint");
    signal_setpoint_f->setColor(Eigen::Vector3d(1.0, 1.0, 1.0));
    signal_disturbance = scaleEffort->addSignal("-disturbance");
    signal_disturbance->setColor(Eigen::Vector3d(1.0, 0.0, 1.0));
    QVPlot->setSizePolicy(QSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding));
    plotLayout->addWidget(QVPlot);

    // control
    QCBEnableDirectControl = new QCheckBox("Direct control");
    QCBEnable = new QCheckBox("Enable PID");
    QCBEnableMeasuredSetpointCheck = new QCheckBox("Measured/setpoint check");
    QCBUseSetpointV = new QCheckBox("Use setpoint_v");
    QCBEnforcePositionLimits = new QCheckBox("Position limits");
    QPBMaintainPosition = new QPushButton("Maintain position");
    QPBSave = new QPushButton("Save configuration");
    QHBoxLayout * controlLayout = new QHBoxLayout;
    controlLayout->setContentsMargins(1, 1, 1, 1);
    controlLayout->addWidget(QCBEnableDirectControl);
    controlLayout->addWidget(QCBEnable);
    controlLayout->addWidget(QCBEnableMeasuredSetpointCheck);
    controlLayout->addWidget(QCBEnforcePositionLimits);
    controlLayout->addWidget(QCBUseSetpointV);
    controlLayout->addWidget(QPBMaintainPosition);
    controlLayout->addWidget(QPBSave);
    QFrame * controlFrame = new QFrame();
    controlFrame->setFrameStyle(QFrame::StyledPanel | QFrame::Sunken);
    controlFrame->setLayout(controlLayout);

    connect(QCBEnableDirectControl, SIGNAL(toggled(bool)), this, SLOT(SlotEnableDirectControl(bool)));
    connect(QCBEnable, SIGNAL(clicked(bool)), this, SLOT(SlotEnable(bool)));
    connect(this, SIGNAL(SignalEnable(bool)), this, SLOT(SlotEnabledEventHandler(bool)));
    connect(QCBEnableMeasuredSetpointCheck, SIGNAL(clicked(bool)), this, SLOT(SlotEnableMeasuredSetpointCheck(bool)));
    connect(QCBEnforcePositionLimits, SIGNAL(clicked(bool)), this, SLOT(SlotEnforcePositionLimits(bool)));
    connect(QCBUseSetpointV, SIGNAL(clicked(bool)), this, SLOT(SlotUseSetpointV(bool)));
    connect(this, SIGNAL(SignalUseSetpointV(bool)), this, SLOT(SlotSetpointVUsedEventHandler(bool)));
    connect(QPBMaintainPosition, SIGNAL(clicked()), this, SLOT(SlotMaintainPosition()));
    connect(QPBSave, SIGNAL(clicked()), this, SLOT(SlotSave()));
    connect(QSBPlotIndex, SIGNAL(valueChanged(int)), this, SLOT(SlotPlotIndex(int)));

    // main layout
    QVBoxLayout * mainLayout = new QVBoxLayout;
    mainLayout->addLayout(gridLayout);
    mainLayout->addLayout(plotLayout);
    mainLayout->addWidget(controlFrame);

    setLayout(mainLayout);

    setWindowTitle(this->GetName().c_str());
    resize(sizeHint());

    // connect signals & slots
    connect(QVWJointsEnabled, SIGNAL(valueChanged()), this, SLOT(SlotEnabledJointsChanged()));
    connect(QVWSetpointPosition, SIGNAL(valueChanged()), this, SLOT(SlotPositionChanged()));
    connect(QVWPGain, SIGNAL(valueChanged()), this, SLOT(SlotConfigurationChanged()));
    connect(QVWDGain, SIGNAL(valueChanged()), this, SLOT(SlotConfigurationChanged()));
    connect(QVWIGain, SIGNAL(valueChanged()), this, SLOT(SlotConfigurationChanged()));
    connect(QVWDeadband, SIGNAL(valueChanged()), this, SLOT(SlotConfigurationChanged()));
    connect(QVWCutoff, SIGNAL(valueChanged()), this, SLOT(SlotConfigurationChanged()));

    // set initial values
    QCBEnableDirectControl->setChecked(DirectControl);
    SlotEnableDirectControl(DirectControl);
}


void mtsPIDQtWidget::ErrorEventHandler(const mtsMessage & message)
{
    this->Logger()->debug("ErrorEventHandler: {}", message);
}


void mtsPIDQtWidget::EnabledEventHandler(const bool & enable)
{
    emit SignalEnable(enable);
}

void mtsPIDQtWidget::SetpointVUsedEventHandler(const bool & use)
{
    emit SignalUseSetpointV(use);
}
