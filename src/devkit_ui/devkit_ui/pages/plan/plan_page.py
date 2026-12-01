from __future__ import annotations

from typing import TYPE_CHECKING

from nicegui import ui

from devkit_ui.pages.delete_dialogs import confirm_delete_row
from devkit_ui.pages.obstacle_cards import attach_mission_obstacle_panel
from devkit_ui.pages.plan.boundary_map_card import BoundaryMapCard
from devkit_ui.pages.plan.mission_queue_card import MissionQueueCard
from devkit_ui.pages.plan.mission_store_card import MissionStoreCard
from devkit_ui.pages.plan.plan_controls_card import PlanControlsCard
from devkit_ui.view_models.mission_view_model import MissionViewModel
from devkit_ui.view_models.obstacle_view_model import ObstacleViewModel
from devkit_ui.view_models.plan_view_model import PlanViewModel
from devkit_ui.view_models.topology_view_model import TopologyViewModel

if TYPE_CHECKING:
    from devkit_ui.view_models.map_authoring_view_model import MapAuthoringViewModel


class PlanPage(ui.column):
    """Everything for planning rows and running missions: boundary, planner, queue, saved missions and obstacles."""

    def __init__(self, plan_vm: PlanViewModel, mission_vm: MissionViewModel,
                 obstacle_vm: ObstacleViewModel, topo_vm: TopologyViewModel,
                 authoring: MapAuthoringViewModel, gps: tuple[float, float] | None) -> None:
        """Compose the Plan page from cards with state isolated per browser session."""
        super().__init__()
        self.classes('w-full gap-0')
        with self:
            state = plan_vm.open_page()

            # The map and its planner controls share one top row and one map instance.
            with ui.row().classes('w-full gap-3 items-start mb-3'):
                boundary = BoundaryMapCard(state, gps)

                async def delete_row(row_id: int) -> None:
                    """Ask for confirmation, then delete the row from the map."""
                    await confirm_delete_row(topo_vm, row_id, authoring.delete_row)

                controls = PlanControlsCard(state, plan_vm, obstacle_vm, boundary.map)

            # Build the queue for this page session, and place the store inside the queue card.
            queue = mission_vm.new_queue()
            with MissionQueueCard(queue, plan_vm, mission_vm, delete_row) as queue_card:
                ui.separator().classes('my-3')
                MissionStoreCard(mission_vm, queue, queue_card.set_run_enabled)

            attach_mission_obstacle_panel(controls.draw_handle)
