// SPDX-License-Identifier: MIT OR LicenseRef-CISST

#include <sawControllers/mtsController.h>
#include <cisstMultiTask/mtsInterfaceProvided.h>

mtsController::mtsController( const std::string& taskname,
			      double period) :
  mtsTaskPeriodic( taskname, period, true ),
  ctl( NULL ),
  mtsEnabled( false ) {

  ctl = AddInterfaceProvided( "Control" );
  if( ctl ){
    
    StateTable.AddData( mtsEnabled, "Enabled" );
    ctl->AddCommandWriteState( StateTable, mtsEnabled, "Enable" );

  }
  else{
    this->Logger()->error("Failed to create interface Control for {}", GetName());
  }

  
}

mtsController::~mtsController(){}

