cmake_minimum_required(VERSION 3.8)
project(audition_msgs VERSION 0.1.0)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AudioFrame.msg"
  "msg/AcousticSource.msg"
  "msg/AcousticSourceArray.msg"
  "msg/SourceAudioFrame.msg"
  "msg/SemanticProgress.msg"
  "msg/SoundClassification.msg"
  "msg/AcousticEvent.msg"
  "msg/CanonicalAcousticEvent.msg"
  "msg/MemoryEvent.msg"
  "msg/MemoryLocation.msg"
  "msg/MemorySpatialEvidence.msg"
  "msg/MemoryPlaceCount.msg"
  "msg/MemoryExposureInterval.msg"
  "msg/MemoryWindowStats.msg"
  "msg/MemoryRevisitProposal.msg"
  "msg/AcousticScene.msg"
  "msg/AttentionTarget.msg"
  "msg/CameraAimProposal.msg"
  "action/LookAtSound.action"
  "action/TrackSound.action"
  "msg/RadarTrack.msg"
  "msg/RadarTrackArray.msg"
  "msg/RadarObservation.msg"
  "msg/RadarObservationArray.msg"
  "msg/RadarAudioCandidate.msg"
  "msg/RadarAudioCandidateArray.msg"
  "msg/VisualBearingObservation.msg"
  "msg/VisualBearingObservationArray.msg"
  "msg/AudioVisualPairHypothesis.msg"
  "msg/AudioVisualPairHypothesisArray.msg"
  "msg/BearingIntersectionCandidate.msg"
  "msg/BearingIntersectionCandidateArray.msg"
  "msg/LocalizedSource.msg"
  "msg/LocalizedSourceArray.msg"
  "msg/Transcript.msg"
  "srv/GetCapabilities.srv"
  "srv/GetIngressStatus.srv"
  "srv/GetCaptureStatus.srv"
  "srv/GetSemanticStatus.srv"
  "srv/ReloadSemanticWorkers.srv"
  "srv/ReloadPipeline.srv"
  "srv/GetPipelineStatus.srv"
  "srv/QueryMemoryEvents.srv"
  "srv/GetMemoryStatus.srv"
  "srv/GetMemoryPlaceSummary.srv"
  "srv/GetMemoryPatterns.srv"
  "srv/GetMemoryRevisitProposals.srv"
  "srv/AcceptMemoryRevisitProposal.srv"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(audition_msgs_contracts test/test_generated_messages.py)
endif()
ament_package()
