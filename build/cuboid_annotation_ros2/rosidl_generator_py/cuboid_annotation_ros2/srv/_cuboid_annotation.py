# generated from rosidl_generator_py/resource/_idl.py.em
# with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
# generated code does not contain a copyright notice


# Import statements for member types

# Member 'camera_matrix'
# Member 'dist_coeffs'
import array  # noqa: E402, I100

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_CuboidAnnotation_Request(type):
    """Metaclass of message 'CuboidAnnotation_Request'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('cuboid_annotation_ros2')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'cuboid_annotation_ros2.srv.CuboidAnnotation_Request')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__srv__cuboid_annotation__request
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__srv__cuboid_annotation__request
            cls._CONVERT_TO_PY = module.convert_to_py_msg__srv__cuboid_annotation__request
            cls._TYPE_SUPPORT = module.type_support_msg__srv__cuboid_annotation__request
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__srv__cuboid_annotation__request

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class CuboidAnnotation_Request(metaclass=Metaclass_CuboidAnnotation_Request):
    """Message class 'CuboidAnnotation_Request'."""

    __slots__ = [
        '_image_path',
        '_camera_matrix',
        '_dist_coeffs',
        '_object_width',
        '_object_height',
        '_object_depth',
    ]

    _fields_and_field_types = {
        'image_path': 'string',
        'camera_matrix': 'sequence<double>',
        'dist_coeffs': 'sequence<double>',
        'object_width': 'double',
        'object_height': 'double',
        'object_depth': 'double',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('double')),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('double')),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.image_path = kwargs.get('image_path', str())
        self.camera_matrix = array.array('d', kwargs.get('camera_matrix', []))
        self.dist_coeffs = array.array('d', kwargs.get('dist_coeffs', []))
        self.object_width = kwargs.get('object_width', float())
        self.object_height = kwargs.get('object_height', float())
        self.object_depth = kwargs.get('object_depth', float())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.image_path != other.image_path:
            return False
        if self.camera_matrix != other.camera_matrix:
            return False
        if self.dist_coeffs != other.dist_coeffs:
            return False
        if self.object_width != other.object_width:
            return False
        if self.object_height != other.object_height:
            return False
        if self.object_depth != other.object_depth:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def image_path(self):
        """Message field 'image_path'."""
        return self._image_path

    @image_path.setter
    def image_path(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'image_path' field must be of type 'str'"
        self._image_path = value

    @builtins.property
    def camera_matrix(self):
        """Message field 'camera_matrix'."""
        return self._camera_matrix

    @camera_matrix.setter
    def camera_matrix(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'd', \
                "The 'camera_matrix' array.array() must have the type code of 'd'"
            self._camera_matrix = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'camera_matrix' field must be a set or sequence and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._camera_matrix = array.array('d', value)

    @builtins.property
    def dist_coeffs(self):
        """Message field 'dist_coeffs'."""
        return self._dist_coeffs

    @dist_coeffs.setter
    def dist_coeffs(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'd', \
                "The 'dist_coeffs' array.array() must have the type code of 'd'"
            self._dist_coeffs = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'dist_coeffs' field must be a set or sequence and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._dist_coeffs = array.array('d', value)

    @builtins.property
    def object_width(self):
        """Message field 'object_width'."""
        return self._object_width

    @object_width.setter
    def object_width(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'object_width' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'object_width' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._object_width = value

    @builtins.property
    def object_height(self):
        """Message field 'object_height'."""
        return self._object_height

    @object_height.setter
    def object_height(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'object_height' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'object_height' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._object_height = value

    @builtins.property
    def object_depth(self):
        """Message field 'object_depth'."""
        return self._object_depth

    @object_depth.setter
    def object_depth(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'object_depth' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'object_depth' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._object_depth = value


# Import statements for member types

# Member 'object_points'
# Member 'rvec'
# Member 'tvec'
# already imported above
# import array

# already imported above
# import builtins

# already imported above
# import math

# already imported above
# import rosidl_parser.definition


class Metaclass_CuboidAnnotation_Response(type):
    """Metaclass of message 'CuboidAnnotation_Response'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('cuboid_annotation_ros2')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'cuboid_annotation_ros2.srv.CuboidAnnotation_Response')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__srv__cuboid_annotation__response
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__srv__cuboid_annotation__response
            cls._CONVERT_TO_PY = module.convert_to_py_msg__srv__cuboid_annotation__response
            cls._TYPE_SUPPORT = module.type_support_msg__srv__cuboid_annotation__response
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__srv__cuboid_annotation__response

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class CuboidAnnotation_Response(metaclass=Metaclass_CuboidAnnotation_Response):
    """Message class 'CuboidAnnotation_Response'."""

    __slots__ = [
        '_object_points',
        '_rvec',
        '_tvec',
        '_success',
        '_message',
    ]

    _fields_and_field_types = {
        'object_points': 'sequence<double>',
        'rvec': 'sequence<double>',
        'tvec': 'sequence<double>',
        'success': 'boolean',
        'message': 'string',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('double')),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('double')),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('double')),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.object_points = array.array('d', kwargs.get('object_points', []))
        self.rvec = array.array('d', kwargs.get('rvec', []))
        self.tvec = array.array('d', kwargs.get('tvec', []))
        self.success = kwargs.get('success', bool())
        self.message = kwargs.get('message', str())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.object_points != other.object_points:
            return False
        if self.rvec != other.rvec:
            return False
        if self.tvec != other.tvec:
            return False
        if self.success != other.success:
            return False
        if self.message != other.message:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def object_points(self):
        """Message field 'object_points'."""
        return self._object_points

    @object_points.setter
    def object_points(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'd', \
                "The 'object_points' array.array() must have the type code of 'd'"
            self._object_points = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'object_points' field must be a set or sequence and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._object_points = array.array('d', value)

    @builtins.property
    def rvec(self):
        """Message field 'rvec'."""
        return self._rvec

    @rvec.setter
    def rvec(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'd', \
                "The 'rvec' array.array() must have the type code of 'd'"
            self._rvec = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'rvec' field must be a set or sequence and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._rvec = array.array('d', value)

    @builtins.property
    def tvec(self):
        """Message field 'tvec'."""
        return self._tvec

    @tvec.setter
    def tvec(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'd', \
                "The 'tvec' array.array() must have the type code of 'd'"
            self._tvec = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'tvec' field must be a set or sequence and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._tvec = array.array('d', value)

    @builtins.property
    def success(self):
        """Message field 'success'."""
        return self._success

    @success.setter
    def success(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'success' field must be of type 'bool'"
        self._success = value

    @builtins.property
    def message(self):
        """Message field 'message'."""
        return self._message

    @message.setter
    def message(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'message' field must be of type 'str'"
        self._message = value


class Metaclass_CuboidAnnotation(type):
    """Metaclass of service 'CuboidAnnotation'."""

    _TYPE_SUPPORT = None

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('cuboid_annotation_ros2')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'cuboid_annotation_ros2.srv.CuboidAnnotation')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._TYPE_SUPPORT = module.type_support_srv__srv__cuboid_annotation

            from cuboid_annotation_ros2.srv import _cuboid_annotation
            if _cuboid_annotation.Metaclass_CuboidAnnotation_Request._TYPE_SUPPORT is None:
                _cuboid_annotation.Metaclass_CuboidAnnotation_Request.__import_type_support__()
            if _cuboid_annotation.Metaclass_CuboidAnnotation_Response._TYPE_SUPPORT is None:
                _cuboid_annotation.Metaclass_CuboidAnnotation_Response.__import_type_support__()


class CuboidAnnotation(metaclass=Metaclass_CuboidAnnotation):
    from cuboid_annotation_ros2.srv._cuboid_annotation import CuboidAnnotation_Request as Request
    from cuboid_annotation_ros2.srv._cuboid_annotation import CuboidAnnotation_Response as Response

    def __init__(self):
        raise NotImplementedError('Service classes can not be instantiated')
