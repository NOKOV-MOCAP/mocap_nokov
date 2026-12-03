#include "mocap_nokov/data_model.h"

namespace mocap_nokov
{

RigidBody::RigidBody() : 
  isTrackingValid(false),
  hasSdkVelocity(false),
  xVel(0.0f),
  yVel(0.0f),
  zVel(0.0f),
  rVel(0.0f),
  rollVel(0.0f),
  pitchVel(0.0f),
  yawVel(0.0f)
{
}

bool RigidBody::hasValidData() const
{
    return isTrackingValid;
}


void ModelDescription::clear()
{
  markerNames.clear();
}

void MarkerSet::clear()
{
  markers.clear();
}


ModelFrame::ModelFrame() : 
    latency(0.0)
{
}

void ModelFrame::clear()
{
  markerSets.clear();
  otherMarkers.clear();
  rigidBodies.clear();
}

DataModel::DataModel():frameNumber(0)
{

}

void DataModel::clear()
{
  dataFrame.clear();
}

}
