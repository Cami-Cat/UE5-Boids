#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Engine/StaticMesh.h"
#include "FishSpeciesData.generated.h"

UCLASS(BlueprintType)
class BOIDS_API USimBoidSpeciesData : public UDataAsset { 
    GENERATED_BODY()

public:
    UPROPERTY(EditAnywhere, Category = "Data")
    FName Name = TEXT("Name");

    UPROPERTY(EditAnywhere, Category = "Visuals")
    UStaticMesh* FishMesh = nullptr;

    UPROPERTY(EditAnywhere, Category = "Data")
    int32 FishDataID = 0;
    
    UPROPERTY(EditAnywhere, Category = "Behaviour Rules")
    bool bIsPredator = false;
    
    UPROPERTY(EditAnywhere, Category = "Behavior Rules", meta = (EditCondition = "bIsPredator"))
    float FrightRadius = 800.0f;
    
    UPROPERTY(EditAnywhere, Category = "Behavior Rules", meta = (EditCondition = "bIsPredator"))
    float ScareWeight = 500.0f;
    
    UPROPERTY(EditAnywhere, Category = "Perception")
    float PeripheralVisionAngle = 75.0f;

    UPROPERTY(EditAnywhere, Category = "Flocking Tuning")
    float NeighborRadius = 350.0f;
    
    UPROPERTY(EditAnywhere, Category = "Flocking Tuning", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float VerticalFreedomMultiplier = 0.05f;

    UPROPERTY(EditAnywhere, Category = "Flocking Tuning")
    float MinSpeed = 200.0f;

    UPROPERTY(EditAnywhere, Category = "Flocking Tuning")
    float MaxSpeed = 600.0f;

    UPROPERTY(EditAnywhere, Category = "Flocking Weights")
    float SeparationWeight = 1.5f;

    UPROPERTY(EditAnywhere, Category = "Flocking Weights")
    float AlignmentWeight = 4.0f;

    UPROPERTY(EditAnywhere, Category = "Flocking Weights")
    float CohesionWeight = 0.5f;

    UPROPERTY(EditAnywhere, Category = "Boids|Wandering")
    float WanderWeight = 1.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Wandering")
    float WanderCircleRadius = 150.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Wandering")
    float WanderCircleDistance = 400.0f;

    UPROPERTY(EditAnywhere, Category = "Boids|Wandering")
    float WanderJitter = 40.0f;
};