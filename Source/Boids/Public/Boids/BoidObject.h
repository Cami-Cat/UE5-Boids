#pragma once

#include "CoreMinimal.h"
#include "FishSpeciesData.h"
#include "BoidObject.generated.h"

USTRUCT()
struct FSpeciesWanderPath {
    GENERATED_BODY()
    FVector TargetAnchor = FVector::ZeroVector;
    float WanderAngle = 0.0f;
    FVector CurrentWanderTargetPoint = FVector::ZeroVector;
    float TimeUntilNextTargetSelection = 0.0f;
};

USTRUCT(BlueprintType)
struct FBoidObject {
    GENERATED_BODY()
public:
    UPROPERTY()
    FVector Location = FVector::ZeroVector;
    UPROPERTY()
    FVector Velocity = FVector::ZeroVector;
    UPROPERTY()
    FVector Acceleration = FVector::ZeroVector;
    UPROPERTY()
    FVector PersonalScale = FVector(1.0f);
    
    int32 MeshInstanceIndex = -1;

    float PersonalSpeedVariance = 1.0f;
    int32 CurrentCellIndex = -1;

    FRotator CurrentVisualRotation = FRotator::ZeroRotator;

    UPROPERTY()
    USimBoidSpeciesData* SpeciesProfile = nullptr;

    FVector PersonalWanderOffset = FVector::ZeroVector;
};