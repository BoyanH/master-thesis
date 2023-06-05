"""
Contains functionality for creating Atlas map annotations (XML)
from CommonRoad scenarios.
"""

import lxml.etree as et
from lxml.builder import ElementMaker
from collections import defaultdict
from enum import Enum
from abc import ABC, abstractmethod

from typing import List, TYPE_CHECKING
if TYPE_CHECKING:
    from . import commonroad
    from . import atlas


E = ElementMaker()


def for_scenario_and_map(scenario: 'commonroad.Scenario', atlas_map: 'atlas.Map') -> str:
    builder = AnnotationsBuilder()

    for lane in scenario.lanelet_network.lanelets:
        section = atlas_map.get_section_for_lane(lane.id)
        atlas_lane = section[lane.id]

        for sign in lane.traffic_signs:
            if sign.is_max_speed:
                builder.add_lane_speed_annotation(atlas_lane, section, sign.max_speed)

    return builder.build()


class XMLType(Enum):
    @property
    def id(self) -> str:
        return str(self.value)


class AnnotationType(XMLType):
    ANNOTATED_TO = 2
    SPEED = 6


class LocationType(XMLType):
    ASSOCIATED_LANE_LOCATION = 4
    LANE_RANGE_LOCATION = 8


class CountedType(XMLType):
    """
    Represent XML types, whose IDs are simply counted up.
    """
    ANNOTATION = 0
    ROAD_SECTION = 1
    LANE = 2


class AnnotationsBuilder:
    def __init__(self):
        self.annotations = []
        pass

    def _add_annotations_from_builder(self, *annotations: 'AnnotationBuilder'):
        self.annotations.extend([
            annotation.build()
            for annotation in annotations
        ])

    def add_lane_speed_annotation(self, lane: 'atlas.Lane', section: 'atlas.RoadSection', speed: float):
        speed_annotation = SpeedAnnotationBuilder(lane, section, speed)
        annotated_to_annotation = AnnotatedToAnnotationBuilder(lane, section, speed_annotation.id)
        self._add_annotations_from_builder(speed_annotation, annotated_to_annotation)

    def build(self) -> str:
        xml = E.boost_serialization(
            E.object(
                E.count(str(len(self.annotations))),
                E.item_version('0'),
                *self.annotations,
                # TODO: document these not being needed; They are boost annotations, but boost seems happy without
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


class TypeCounter:
    def __init__(self):
        self._counter_dict = defaultdict(lambda: 0)

    def __getitem__(self, item: 'CountedType'):
        count = self._counter_dict[item]
        self._counter_dict[item] += 1
        return count


class AnnotationBuilder(ABC):
    _type_counter = TypeCounter()
    _ANNOTATION_IDENTIFIER = 'annotation_identifier'

    def __init__(self, lane: 'atlas.Lane', section: 'atlas.RoadSection'):
        self.lane = lane
        self.section = section
        self.id = str(self._type_counter[CountedType.ANNOTATION])

    @property
    @abstractmethod
    def type(self) -> AnnotationType:
        pass

    def build(self):
        return E.item(
            E.annotationId(
                E.identifier(
                    self.id,
                )
            ),
            E.entityType(self.type.id),
            E.annotationEntity(
                E.entityBase(
                    E.entityType(self.type.id),
                ),
                *self.build_annotation_entity(),
            ),
            *self.build_annotation_location(),
        )

    def build_annotation_entity(self) -> List['et._Element']:
        return []

    def build_annotation_location(self) -> List['et._Element']:
        return []


class SpeedAnnotationBuilder(AnnotationBuilder):
    def __init__(self, lane: 'atlas.Lane', section: 'atlas.RoadSection', speed: float):
        super().__init__(lane, section)
        self.max_speed = speed

    @property
    def type(self):
        return AnnotationType.SPEED

    def build_annotation_entity(self) -> List['et._Element']:
        return [
            E.annotatedSpeedLimit(
                E.value(format_float(self.max_speed))
            )
        ]

    def build_annotation_location(self) -> List['et._Element']:
        return LaneRangeLocationBuilder(self.lane, self.section).build()


class AnnotatedToAnnotationBuilder(AnnotationBuilder):
    def __init__(self, lane: 'atlas.Lane', section: 'atlas.RoadSection', annotation_id: str):
        super().__init__(lane, section)
        self._annotation_id = annotation_id

    @property
    def type(self) -> AnnotationType:
        return AnnotationType.ANNOTATED_TO

    def build_annotation_entity(self) -> List['et._Element']:
        return [
            E.annotatedToAnnotationId(
                E.identifier(self._annotation_id)
            )
        ]

    def build_annotation_location(self) -> List['et._Element']:
        return AssociatedLaneLocationBuilder(self.lane, self.section).build()


class LocationBuilder(ABC):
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
    _counter = TypeCounter()
    _section2id = defaultdict(lambda: AssociatedLaneLocationBuilder._counter[CountedType.ROAD_SECTION])

    def __init__(self, lane: 'atlas.Lane', road_section: 'atlas.RoadSection'):
        self.lane = lane
        self.section = road_section
        self.section_id = str(self._section2id[self.section.id])
        self.lane_index = str(self.lane.index)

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
                E.lowerBound(format_float(0)),
                E.upperBound(format_float(self.lane.length))
            )
        ]


def format_float(number: float):
    return f'{number:.17E}'.lower()

