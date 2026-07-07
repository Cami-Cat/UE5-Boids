#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "BlueprintBoidObject.h"
#include "BlueprintBoidManager.generated.h"

UCLASS()
class BOIDS_API AInteractableBoidManager : public AActor
{
    GENERATED_BODY()
    
public:	
    AInteractableBoidManager();
    virtual void Tick(float DeltaTime) override;

    UFUNCTION(BlueprintCallable, Category = "Boid Manager")
    void RegisterFish(AActor* FishActor, UBoidSpeciesData* SpeciesData);

    UFUNCTION(BlueprintCallable, Category = "Boid Manager")
    void UnregisterFish(AActor* FishActor);

    UFUNCTION(BlueprintCallable, Category = "Boid Manager")
    void SetFishState(AActor* FishActor, EBoidState NewState);

    UFUNCTION(BlueprintCallable, Category = "Boid Manager")
    void UpdateFishRuntimeStats(AActor* FishActor, float NewSpeed, float NewMaxSpeed, FVector NewTarget, bool bUseTarget);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boid Bounds")
    FVector SimulationCenter = FVector::ZeroVector;

    // The half-size extents of the box boundary.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boid Bounds")
    FVector BoxExtents = FVector(1000.f, 1000.f, 500.f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boid Optimization")
    bool bUseSubstepping = true;

    // The target internal frame rate for the math simulation. Do not change this, usually.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boid Optimization", meta = (EditCondition = "bUseSubstepping"))
    float SubstepTime = 0.01666f;

    // The maximum number of substeps allowed before we want to throttle any more simulation ticks.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boid Optimization", meta = (EditCondition = "bUseSubstepping"))
    int32 MaxSubstepsPerFrame = 4;

    // The maximum number of boids allowable in our boids array.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boid Optimization")
    int32 MaximumBoids = 200;

    UFUNCTION(BlueprintCallable, Category = "Boid Optimization")
    bool AreMaxBoidsMet();

private:
    UPROPERTY()
    TArray<UBoidComponentData*> ManagedFish;

    FVector CalculateObstacleAvoidance(const FVector& Location, const FVector& Velocity, float Distance, AActor* CurrentFishActor);

    FVector GetRandomPointInBounds() const;

    // Remainder accumulation tracker
    float Accumulator = 0.0f;

    // Move the actual boid simulation logic out of Tick into its own internal fixed-time function
    void SimulateBoids(float FixedDeltaTime, const TArray<UBoidComponentData*>& ActiveBoids);
    float ClampedRollSize(float Value, float MaxRoll);
};