```mermaid
sequenceDiagram
    title Plan and Execute on NOVA's command routines service

    actor User
    participant Widget as CommandRoutinePlannerWidget
    participant Runner as RoutineRunner
    participant Exchange as routine_exchange
    participant Service as routine_service
    participant API as NOVA command routines
    participant Planner as PlanningOrchestrator
    participant Controller as CommandRoutinePlannerController

    rect rgb(40, 40, 60)
    Note over User,Controller: Plan (button, Load or live update)
    User->>Widget: clicks "Plan"
    Widget->>Widget: events.plan_requested -> _plan_on_nova()
    Widget->>Runner: plan()
    Runner->>Exchange: resolved_routines_for(config, stage)
    Exchange-->>Runner: one routine per TCP, poses inline in world
    alt more than one TCP
        Runner-->>User: notification, nothing is planned
    else one TCP
        Runner->>Service: plan_routine(cell, routine, controller)
        Service->>API: POST /experimental/cells/{cell}/command-routines/plan
        alt planned
            API-->>Service: joint_trajectory, motions, commands
            Runner->>Planner: adopt_plan(joint_trajectory)
            Planner->>Controller: events.plan_complete
            Controller->>Planner: visualize_trajectory()
            Planner->>API: forward kinematics for the preview curve
        else refused
            API-->>Service: CommandRoutineFailure
            Runner-->>User: notification "... at command N"
        end
    end
    end

    rect rgb(40, 60, 40)
    Note over User,Controller: Execute (only while the routine equals the planned one)
    User->>Widget: clicks "Execute"
    Widget->>Runner: execute()
    Runner->>Service: start_run(cell, plan, controller, motion_group)
    Service->>API: POST .../command-routines/runs
    loop every 0.25 s until COMPLETED, FAILED or STOPPED
        Runner->>Service: get_run(run)
        Service->>API: GET .../runs/{run}
        Runner->>Widget: status, current command
    end
    opt user clicks "Stop"
        Widget->>Runner: stop()
        Runner->>Service: stop_run(run)
        Service->>API: POST .../runs/{run}/stop
    end
    end
```
