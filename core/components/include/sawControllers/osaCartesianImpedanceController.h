// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2016-2023 Johns Hopkins University

// Authors: Preetham Chalasani
// Created on: 2016-11-07

#ifndef _osaCartesianImpedanceController_h
#define _osaCartesianImpedanceController_h

#include <cisstParameterTypes/prmCartesianImpedance.h>
#include <cisstParameterTypes/prmForceCartesianSet.h>
#include <cisstParameterTypes/prmPositionCartesianGet.h>
#include <cisstParameterTypes/prmVelocityCartesianGet.h>

// Always include last
#include <sawControllers/sawControllersExport.h>

class CISST_EXPORT osaCartesianImpedanceController
{
public:
    osaCartesianImpedanceController(void);
    ~osaCartesianImpedanceController(){}

    void SetGoal(const prmCartesianImpedance & goal);
    void ResetGoal(void);
    void Update(const prmPositionCartesianGet & pose,
                const prmVelocityCartesianGet & twist,
                prmForceCartesianSet & wrenchBody,
                const bool needWrenchInBody = false);

private:
    prmCartesianImpedance m_goal;
};

#endif // _osaCartesianImpedanceController_h
