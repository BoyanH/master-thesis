# TODO: these should be relative imports after a better package structure is implemented
from adaptors import atlas, commonroad


def create_map():
    scenario_path = "/home/hristov/uni/commonroad/commonroad-scenarios/scenarios/recorded/NGSIM/Lankershim/USA_Lanker-1_1_T-1.xml"

    # TODO: also adapt the reader?
    scenario, planning_problem_set = commonroad.CommonRoadFileReader(scenario_path).open()
    return atlas.FullAtlasData(scenario, planning_problem_set)


# TODO: WIP, file currently serves as a simple tester, but should provide a higher level functionality,
#       perhaps just a method load_scenarios_as_atlas_map(scenario_path)
# TODO: For the initial vehicle position, we would perhaps need a third adapter
if __name__ == '__main__':
    data = create_map()
    print(data)
