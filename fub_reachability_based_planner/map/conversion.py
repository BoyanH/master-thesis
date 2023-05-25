from .adaptors import atlas, commonroad

# TODO: very quick and dirty, just to test package structure


def load_cr_scenario_as_atlas_map(
        scenario_path: str = '/home/hristov/uni/commonroad/commonroad-scenarios/scenarios/recorded/NGSIM/Lankershim/USA_Lanker-1_1_T-1.xml',
) -> atlas.FullAtlasData:

    scenario, planning_problem_set = commonroad.CommonRoadFileReader(scenario_path).open()
    return atlas.FullAtlasData(scenario, planning_problem_set)
