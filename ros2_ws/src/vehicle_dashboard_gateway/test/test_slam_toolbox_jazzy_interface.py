"""Guard the installed Jazzy DeserializePoseGraph wire contract."""

from geometry_msgs.msg import Pose2D
from slam_toolbox.srv import DeserializePoseGraph


def test_deserialize_pose_graph_matches_ros_jazzy_service():
    request = DeserializePoseGraph.Request()
    response = DeserializePoseGraph.Response()

    assert request.START_AT_GIVEN_POSE == 2
    assert request.get_fields_and_field_types() == {
        'filename': 'string',
        'match_type': 'int8',
        'initial_pose': 'geometry_msgs/Pose2D',
    }
    assert isinstance(request.initial_pose, Pose2D)
    assert response.get_fields_and_field_types() == {}
    assert not hasattr(response, 'RESULT_SUCCESS')
