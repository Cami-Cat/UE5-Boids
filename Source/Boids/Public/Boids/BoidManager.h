#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Async/ParallelFor.h"
#include "BoidObject.h"
#include "BoidObstacleComponent.h"
#include "BoidManager.generated.h"

UCLASS()
class BOIDS_API ABoidManager : public AActor {
    GENERATED_BODY()   
public:
    ABoidManager();

protected:
    virtual void BeginPlay() override;

public:
    virtual void Tick(float DeltaTime) override;

    static ABoidManager* GetBoidManagerInstance(const UObject* WorldContextObject);

    UPROPERTY(EditAnywhere, Category = "Boids|Setup")
    bool bRunSimulation = true;

    UPROPERTY(EditAnywhere, Category = "Boids|Setup")
    TMap<USimBoidSpeciesData*, int32> SpeciesSpawnMap;

    UPROPERTY(EditAnywhere, Category = "Boids|Setup")
    float SpawnRadius = 1000.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Setup")
    bool bEnableBoidCollision = false;

    // This is the level the fish will spawn at and the level that the fish cannot pass.
    UPROPERTY(EditAnywhere, Category = "Boids|Setup|Limits")
    float DesiredZ = 0.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Setup|Limits")
    float CeilingBufferThickness = 200.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Weights")
    float BoundsWeight = 2.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Bounds")
    float BoundsRadius = 2000.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Spatial Grid")
    FVector GridDimensions = FVector(20.0f, 20.0f, 20.0f);

    UPROPERTY(EditAnywhere, Category = "Boids|Spatial Grid")
    float CellSize = 300.0f;

private:

    TArray<FBoidObject> Boids;
    
    TArray<TArray<int32>> GridCells;
    int32 TotalGridCells = 0;
    FVector GridOrigin;
    
    TArray<FVector> ParallelAccelarations;
    FVector CalculateBoidForcesParallel(int32 CurrentBoidIndex, float DeltaTime) const;
    int32 GetCellIndex(const FVector& Location) const;
    void UpdateSpatialGrid();
    
    TMap<USimBoidSpeciesData*, FSpeciesWanderPath> SpeciesWanderPaths;
    void UpdatePerSpeciesWanderTargets(float DeltaTime);
    
    FVector GlobalWanderTarget = FVector::ZeroVector;
    bool bUseGlobalWanderTarget = false;

    UPROPERTY()
    TMap<USimBoidSpeciesData*, UInstancedStaticMeshComponent*> MeshComponentsMap;

public:

    UFUNCTION(BlueprintCallable, Category = "Boids|Avoidance")
    void RegisterStaticObstacle(FVector Location, float Radius, float ForceWeight);

    UFUNCTION()
    void AddBoidToSim(USimBoidSpeciesData* InData, UInstancedStaticMeshComponent* InstancedStaticMeshComponent);
    
    UFUNCTION()
    void RemoveBoidFromSim(int32 BoidId);

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Mutation")
    void QueueAddBoidToSim(USimBoidSpeciesData* InData);

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Mutation")
    void QueueRemoveBoidFromSim(int32 BoidId);

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Interaction")
    FVector GetBoidLocation(int32 BoidId);

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Interaction")
    int32 GetClosestBoidIndex(FVector AtLocation, float InRange);

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Running")
    void SetSimulationRun(bool bShouldSimulationRun);

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Running")
    bool GetIsSimulationRunning();

    UFUNCTION()
    bool AreActionsQueued();

    UFUNCTION()
    void RunQueuedActions();

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Mutation")
    void SetGlobalWanderTarget(FVector Location, bool bUseTarget);

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Mutation")
    void RemoveGlobalWanderTarget();

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Information")
    FVector GetGlobalWanderTargetPosition();

    UFUNCTION(BlueprintCallable, Category = "Boids|Simulation Information")
    int32 GetTotalBoidCount();


private:

    TArray<FBoidObstacle> FramePredators;    
    TArray<FBoidObstacle> StaticObstacles;

    TArray<int32> QueuedDeletions;
    TArray<USimBoidSpeciesData*> QueuedAdditions;

    FVector CalculateObstacleAvoidance(const FVector& BoidLocation) const;
    void SpawnStoredSpecies();
    void RegisterSpecies(USimBoidSpeciesData* Species);
    bool CanSpawnSpecies(USimBoidSpeciesData* Species);

    UInstancedStaticMeshComponent* GetMeshOfSpecies(USimBoidSpeciesData* Species);

};