#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "BlueprintBoidSpeciesData.generated.h"

UCLASS(BlueprintType)
class BOIDS_API UBoidSpeciesData : public UPrimaryDataAsset {
    GENERATED_BODY()

public:
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Stats")
    float DefaultSpeed = 200.f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Stats")
    float MaxSpeed = 400.f;

    // The radius that we should check for other fish to consider them as "neighbours."
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Radii")
    float NeighborhoodRadius = 300.f;

    // The radius in which our Separation weight should apply to other fish.
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Radii")
    float AvoidanceRadius = 100.f;

    // How much should this fish synchronize with it's neighbours?
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Weights")
    float AlignmentWeight = 1.0f;

    // How closely do we want to bond together with our neighbours?
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Weights")
    float CohesionWeight = 1.0f;

    // How much do we want to spread from our counterparts?
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Weights")
    float SeparationWeight = 1.5f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Weights")
    float TargetWeight = 2.0f;

    // How far away should static obstacles be detected?
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Avoidance")
    float ObstacleAvoidanceDistance = 250.f;

    // How hard should the fish avoid any incoming obstacles?
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Avoidance")
    float AvoidanceWeight = 5.0f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Wander")
    float WanderWeight = 0.8f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Wander")
    float WanderRadius = 150.f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Wander")
    float WanderDistance = 250.f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Wander")
    float WanderJitter = 40.f;
    
    // Higher values turn faster, lower values are smoother
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Rotation")
    float RotationSmoothness = 4.0f;

    // Prevents fish from swimming vertically straight up/down
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Rotation")
    float MaxPitchAngle = 45.0f;

    // How hard the fish tilts/rolls into a sharp turn
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Boid Rotation")
    float BankingIntensity = 1.5f;
};