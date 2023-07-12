"""
Contains functionality for creating Atlas map annotations (XML)
from CommonRoad scenarios.
Use the function `for_scenario_and_map`, which returns the
annotations in XML format.

Notes
-----
The function `for_scenario_and_map` gives an overview
of the functionality for creating annotations for
a CommonRoad scenario and an Atlas map.
It directly uses the AnnotationBuilder, which defines
how the multiple annotations for each speed limit and traffic light
are built, as well as the general structure of the XML format.

Each specific annotation, an <item> in the XML format, is
built with a concrete implementation (subclass) of
the generic AnnotationBuilder. The generic builder builds
the common structure, concrete implementations the rest.

Similarly, the location entity of each annotation is
build with a concrete implementation of the
abstract LocationBuilder.

See fub_arnd_maps/maps/thielallee_with_all_junctions.xml
for an example of the XML format of the annotations.

For investigation of the format, as well as some
technical overview of the implementation approach,
see prototyping/annotation-investigation.ipynb
and prototyping/annotation-info-from-cr.ipynb
"""

import numpy as np
import lxml.etree as et
import pymap3d as pm
import fub_reachability_based_planner.utils as utils
from lxml.builder import ElementMaker
from enum import Enum
from abc import ABC, abstractmethod

from typing import List, Tuple, Optional, Iterator, TYPE_CHECKING
if TYPE_CHECKING:
    from . import commonroad
    from . import atlas

E = ElementMaker()


def for_scenario_and_map(scenario: 'commonroad.Scenario', atlas_map: 'atlas.Map') -> str:
    """
    Returns
    -------
    str
        The annotations for a CommonRoad scenario and an atlas map.
        Currently, only speed and traffic light annotations are implemented.
    """
    builder = AnnotationsBuilder()

    lanelet2section = {}
    lanelet2lane = {}

    for lane in scenario.lanelet_network.lanelets:
        section = atlas_map.get_section_for_lane(lane.id)
        atlas_lane = section[lane.id]

        lanelet2section[lane.id] = section
        lanelet2lane[lane.id] = atlas_lane

        # Add speed annotations
        for sign in lane.traffic_signs:
            if sign.is_max_speed:
                builder.add_lane_speed_annotation(atlas_lane, section, sign.max_speed)

    # Add traffic light annotations and references to the lanes they control
    for traffic_light in scenario.lanelet_network.traffic_lights:
        lanes_in_sections = [
            (lanelet2lane[lanelet.id], lanelet2section[lanelet.id])
            for lanelet in traffic_light.controlled_lanelets
        ]
        builder.add_traffic_light_annotation(traffic_light, lanes_in_sections)

    return builder.build()


class XMLType(Enum):
    """
    Represent a type in the XML format.
    Either entire annotations, as in AnnotationType,
    or subsections of these, as in LocationType.
    """
    @property
    def id(self) -> str:
        return str(self.value)


class AnnotationType(XMLType):
    """
    Represents annotation entity types in the XML
    format, as seen in <item>...<entityType>TYPE</entityType>...</item>
    """
    TRAFFIC_LIGHT = 1
    # Contains lane information for annotations otherwise not
    # E.g. traffic lights
    ANNOTATED_TO = 2
    SPEED = 6


class LocationType(XMLType):
    """
    Represents annotation location types in the XML format,
    as seen in <item>...<locationType>TYPE</locationType>...</item>
    """
    ASSOCIATED_LANE_LOCATION = 4
    WGS_LOCATION = 7
    LANE_RANGE_LOCATION = 8


class AnnotationsBuilder:
    """
    Builder for all the annotations.
    Defines convenient add_traffic_light_annotations
    and add_lane_speed_annotation methods, which each
    build all the necessary annotations for these entities.
    """

    def __init__(self):
        self.annotation_builders: List['AnnotationBuilder'] = []

    def add_traffic_light_annotation(
            self,
            traffic_light: 'commonroad.TrafficLight',
            lanes_in_sections: List[Tuple['atlas.Lane', 'atlas.RoadSection']],
    ):
        traffic_light_annotation = TrafficLightAnnotationBuilder(traffic_light)
        annotated_to_annotations = [
            AnnotatedToAnnotationBuilder(lane, section, traffic_light_annotation.id)
            for lane, section in lanes_in_sections
        ]

        self.annotation_builders.append(traffic_light_annotation)
        self.annotation_builders.extend(annotated_to_annotations)

    def add_lane_speed_annotation(self, lane: 'atlas.Lane', section: 'atlas.RoadSection', speed: float):
        speed_annotation = SpeedAnnotationBuilder(lane, section, speed)
        annotated_to_annotation = AnnotatedToAnnotationBuilder(lane, section, speed_annotation.id)

        self.annotation_builders.append(speed_annotation)
        self.annotation_builders.append(annotated_to_annotation)

    def build(self) -> str:
        xml = E.boost_serialization(
            E.object(
                E.count(str(len(self.annotation_builders))),
                E.item_version('0'),
                *self._yield_built_annotations(),

                # The following XML attributes are usually contained in the
                # annotations, but are not required. These are created by the Boost
                # serialization library, but are not required by it for deserialization.

                # class_id='0',
                # tracking_level='0',
                # version='0',
            ),
            signature='serialization::archive',
            version='15',
        )
        return et.tostring(
            xml,
            pretty_print=True,
            doctype=(
                '<?xml version="1.0" encoding="UTF-8" standalone="yes" ?>\n'
                '<!DOCTYPE boost_serialization>'
            ),
        ).decode('utf8')

    def _yield_built_annotations(self) -> Iterator['et._Element']:
        for builder in self._yield_annotation_builders_with_set_params():
            yield builder.build()

    def _yield_annotation_builders_with_set_params(
            self,
    ) -> Iterator['AnnotationBuilder.ReadyAnnotationBuilder']:
        """
        Assigns all needed annotation builder parameters, currently just annotation IDs.
        Building annotations prior to this is otherwise impossible, as expressed
        by the AnnotationBuilder.ReadyAnnotationBuilder interface. See the
        class documentation for more technical background.
        """
        unique_used_ids = set()
        for annotation in self.annotation_builders:
            annotation_id = annotation.static_id
            if not annotation_id:
                continue
            elif annotation_id not in unique_used_ids:
                unique_used_ids.add(annotation_id)
            else:
                raise ValueError(
                    f'Duplicate annotation ID "{annotation_id}". '
                    f'Some annotation builder must be using a non-unique ID in its id() property.'
                )

        id_assigner = utils.SkippingCounter(unique_used_ids)
        for annotation in self.annotation_builders:
            annotation_id = annotation.static_id or id_assigner.next()
            yield annotation.set_params(annotation_id=annotation_id)


class AnnotationBuilder(ABC):
    """
    Abstract builder for all annotation entities.
    Entity-specific builders need to implement abstract methods.

    The set_params() method needs to be called before
    an annotation could  be built.
    See the subclass ReadyAnnotationBuilder for technical background on that.
    """

    def __init__(self):
        # see set_params and ReadyAnnotationBuilder
        # can be used only in build() methods
        self.id = _AnnotationId()

    @property
    @abstractmethod
    def type(self) -> AnnotationType:
        pass

    @property
    def static_id(self) -> Optional[int]:
        """
        Static annotation id.
        Implement this method when the ID of an annotation
        can be determined.
        """
        return None

    def _build(self) -> 'et._Element':
        return E.item(
            E.annotationId(
                E.identifier(
                    self.id.get(),
                )
            ),
            E.entityType(self.type.id),
            E.annotationEntity(
                # This otherwise would need to go here,
                # but the traffic light annotations are mistaken
                # and have their entityType in the "poleBase" :/
                # E.entityBase(
                #     E.entityType(self.type.id),
                # ),
                *self.build_annotation_entity(),
            ),
            *self.build_annotation_location(),
        )

    @abstractmethod
    def build_annotation_entity(self) -> List['et._Element']:
        pass

    @abstractmethod
    def build_annotation_location(self) -> List['et._Element']:
        pass

    class ReadyAnnotationBuilder:
        """
        Represents an AnnotationBuilder with all needed params set.
        Only such builders can be built, as otherwise needed parameters might be missing.
        Can be seen as pure syntactic sugar "banning" the build() method to be
        used before the parametrize() method.

        Notes
        -----
        A single Atlas map annotation entity, such as a traffic light,
        often requires multiple annotation entities,
        such as position and controlled lanes.
        More specifically, one annotation defines the traffic light and its
        position, a separate annotation for each lane defines that this lane is
        being controlled by that particular traffic light.
        The latter annotations needs to refer to the prior by means of its ID.
        Furthermore, as a lane can have many other annotations,
        such as speed limits, stop line, etc., it's often impossible
        to compute a **unique** identifier for every single annotation.
        For many annotations, the exact ID is not important, as long as it's
        indeed unique. For others, such as traffic lights, however,
        the same ID needs to be used in other places,
        such as when simulating the states of a traffic light.

        By defining the ID as a parameter to be set later, it can be passed to
        other annotation builders requiring it, but set it just prior to building
        the annotation, when more information on available successive IDs is available.
        """
        def __init__(self, builder: 'AnnotationBuilder'):
            self._builder = builder

        def build(self) -> 'et._Element':
            return self._builder._build()

    def set_params(self, annotation_id: int) -> 'ReadyAnnotationBuilder':
        self.id.set(annotation_id)
        return self.ReadyAnnotationBuilder(self)


class SpeedAnnotationBuilder(AnnotationBuilder):
    """
    Builder for maximum allowed speed on a lane.
    """

    def __init__(self, lane: 'atlas.Lane', section: 'atlas.RoadSection', speed: float):
        super().__init__()
        self.lane = lane
        self.section = section
        self.max_speed = speed

    @property
    def type(self):
        return AnnotationType.SPEED

    def build_annotation_entity(self) -> List['et._Element']:
        return [
            E.entityBase(
                E.entityType(self.type.id),
            ),
            E.annotatedSpeedLimit(
                E.value(_format_float(self.max_speed))
            )
        ]

    def build_annotation_location(self) -> List['et._Element']:
        return LaneRangeLocationBuilder(self.lane, self.section).build()


class AnnotatedToAnnotationBuilder(AnnotationBuilder):
    """
    Builder for annotation to annotation entities.

    Notes
    -----
    The ANNOTATION_TO type seems to be used to add additional information
    to annotations, in a somewhat similar manner to the Entity-Attribute-Value (EAV)
    model. For example, a traffic light annotation only contains
    information about the traffic light. The lanes it controls
    are encoded as separate ANNOTATION_TO annotation, containing
    the traffic light and lane IDS.

    See autonomos_ams_annotation_lib/entity/AnnotationTo.h
    """
    def __init__(
            self,
            lane: 'atlas.Lane',
            section: 'atlas.RoadSection',
            annotation_id: '_AnnotationId'
    ):
        super().__init__()
        self.lane = lane
        self.section = section
        self._annotation_id = annotation_id

    @property
    def type(self) -> AnnotationType:
        return AnnotationType.ANNOTATED_TO

    def build_annotation_entity(self) -> List['et._Element']:
        return [
            E.entityBase(
                E.entityType(self.type.id),
            ),
            E.annotatedToAnnotationId(
                E.identifier(self._annotation_id.get())
            )
        ]

    def build_annotation_location(self) -> List['et._Element']:
        return AssociatedLaneLocationBuilder(self.lane, self.section).build()


class TrafficLightAnnotationBuilder(AnnotationBuilder):
    """
    Builder for traffic light annotations.
    """

    def __init__(self, traffic_light: 'commonroad.TrafficLight'):
        super().__init__()
        self._traffic_light = traffic_light

    @property
    def static_id(self) -> Optional[int]:
        return self._traffic_light.id

    @property
    def type(self) -> AnnotationType:
        return AnnotationType.TRAFFIC_LIGHT

    def build_annotation_entity(self) -> List['et._Element']:
        return [
            E.poleBase(
                E.entityBase(
                    E.entityType('1'),
                ),
                E.poleHeight(
                    E.doubleType('1'),
                ),
            )
        ]

    def build_annotation_location(self) -> List['et._Element']:
        latitude, longitude, altitude = pm.enu2geodetic(
            *self._traffic_light.position,
            0, 0, 0,  # reference point
            deg=True,
        )
        # From AbsoluteOrientedAnnotation.h, we know the angle is
        # expected in the non-mathematically-standard clockwise-direction, hence the "-" part.
        # The +180 rotation was honestly found empirically.
        heading_angle = 180 - np.rad2deg(self._traffic_light.heading_angle)
        return WGSLocationBuilder(latitude, longitude, altitude, heading_angle).build()


class LocationBuilder(ABC):
    """
    Generic builder for the location entity
    of annotations.
    """
    @property
    @abstractmethod
    def type(self) -> LocationType:
        pass

    def build(self):
        return [
            E.locationType(self.type.id),
            E.annotationLocation(
                *self.build_location(),
            )
        ]

    @abstractmethod
    def build_location(self) -> List['et._Element']:
        pass


class LaneLocationBuilder(LocationBuilder, ABC):
    """
    Generic builder for a location entity representing a lane.
    Concrete implementations include associated lanes
    and ranges within lanes.
    """

    _section2id = {}

    def __init__(self, lane: 'atlas.Lane', road_section: 'atlas.RoadSection'):
        self.lane = lane
        self.section = road_section
        self.section_id = self._get_section_annotation_id(self.section.id)
        self.lane_index = str(self.lane.index)

    @classmethod
    def _get_section_annotation_id(cls, cr_section_id) -> str:
        """
        The IDs of sections in the atlas annotations seem to be sequential.
        This method maps CommonRoad IDs to sequential IDs in the order
        the IDs were seen.
        """
        if cr_section_id not in cls._section2id:
            cls._section2id[cr_section_id] = str(len(cls._section2id))

        return cls._section2id[cr_section_id]

    def build_lane_location(self) -> 'et._Element':
        return E.laneId(
            E.lane(self.lane_index),
            E.roadSection(
                E.roadSectionId(self.section_id),
                E.roadSectionUniqueId(
                    E.identifierData(
                        # The annotations don't contain the real identifier data
                        *[E.item('0') for _ in range(len(self.section.identifier.data))]
                    )
                )
            ),
            E.laneUniqueId(
                E.identifierData(
                    *[E.item(str(value)) for value in self.lane.identifier.data]
                )
            )
        )


class AssociatedLaneLocationBuilder(LaneLocationBuilder):
    """
    Builder for location entity
    specifying an entire lane.
    """

    @property
    def type(self) -> LocationType:
        return LocationType.ASSOCIATED_LANE_LOCATION

    def build_location(self) -> List['et._Element']:
        return [
            E.associatedLocationBase(
                E.locationBase(
                    E.locationType(self.type.id),
                )
            ),
            E.associatedWithLaneId(
                self.build_lane_location()
            )
        ]


class LaneRangeLocationBuilder(LaneLocationBuilder):
    """
    Builder for location entity
    specifying a subset (range) within a lane.
    """

    @property
    def type(self) -> LocationType:
        return LocationType.LANE_RANGE_LOCATION

    def build_location(self) -> List['et._Element']:
        return [
            E.locationBase(
                E.locationType(self.type.id),
            ),
            E.lane(
                super().build_lane_location()
            ),
            E.range(
                E.lowerBound(_format_float(0)),
                E.upperBound(_format_float(self.lane.length))
            )
        ]


class WGSLocationBuilder(LocationBuilder):
    """
    Builder for absolute location coordinates
    in the WGS (World Geodetic System) coordinate system.

    It's specified by
    latitude, longitude, altitude and heading_angle.
    """

    def __init__(
            self,
            latitude: float,
            longitude: float,
            altitude: float,
            heading_angle: float,
    ):
        self.latitude = latitude
        self.longitude = longitude
        self.altitude = altitude
        self.heading_angle = heading_angle

    @property
    def type(self) -> LocationType:
        return LocationType.WGS_LOCATION

    def build_location(self) -> List['et._Element']:
        return [
            E.absolutePointLocationBase(
                E.absoluteLocationBase(
                    E.locationBase(
                        E.locationType(self.type.id),
                    ),
                ),
                E.absolutePointLocationWgsPosition(
                    E.latitude(
                        E.latitudeInDegree(
                            E.value(
                                _format_float(self.latitude),
                            ),
                        ),
                    ),
                    E.longitude(
                        E.longitudeInDegree(
                            E.value(
                                _format_float(self.longitude),
                            ),
                        ),
                    ),
                    E.altitude(
                        E.altitudeInMeter(
                            E.value(
                                _format_float(self.altitude),
                            ),
                        ),
                    ),
                ),
            ),
            E.AbsoluteOrientedPointLocationHeading(
                E.HeadingAngle(
                    E.value(
                        _format_float(self.heading_angle),
                    ),
                ),
            ),
        ]


class _AnnotationId:
    """
    Represents an annotation id.
    This value is handled by the AnnotationBuilder and
    is only accessible within the build methods of annotations.
    The functionality allows annotation builders to define their IDs with the
    `static_id` property, but have one assigned if this isn't feasible.

    Refactor into a general _AnnotationParameter if needed,
    decided to keep it simple for now
    as no other parameters are required.
    """
    def __init__(self):
        self._value = None

    def set(self, value: any):
        self._value = str(value)

    def get(self) -> str:
        assert self._value is not None, (
            '_AnnotationId accessed before it has been assigned. '
            'Are you using this value outside of the build methods?'
        )

        return self._value


def _format_float(number: float) -> str:
    """
    Formats floats as expected in Atlas annotations.
    """
    return f'{number:.17E}'.lower()
