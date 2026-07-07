// FishBoidTypes.h
#pragma once

#include "CoreMinimal.h"
#include "BlueprintBoidSpeciesData.h"
#include "BlueprintBoidObject.generated.h"

UENUM(BlueprintType)
enum class EBoidState : uint8 {
    Active,
    Inactive
};

USTRUCT(BlueprintType)
struct FBoidData {
    GENERATED_BODY()

    UPROPERTY(BlueprintReadWrite)
    FVector Location = FVector::ZeroVector;

    UPROPERTY(BlueprintReadWrite)
    FVector Velocity = FVector::ZeroVector;

    UPROPERTY(BlueprintReadWrite)
    EBoidState CurrentState = EBoidState::Active;

    UPROPERTY(BlueprintReadWrite)
    float CurrentSpeed = 200.f;

    UPROPERTY(BlueprintReadWrite)
    FRotator CurrentRotation = FRotator::ZeroRotator;

    UPROPERTY(BlueprintReadWrite)
    float MaxSpeed = 400.f;

    UPROPERTY(BlueprintReadWrite)
    FVector IndividualTarget = FVector::ZeroVector;

    UPROPERTY(BlueprintReadWrite)
    bool bHasCustomTarget = false;

    UPROPERTY(BlueprintReadWrite)
    FVector LastWanderTarget = FVector::ForwardVector;

    UPROPERTY(BlueprintReadWrite)
    FVector PersonalWanderTarget = FVector::ZeroVector;

    UPROPERTY(BlueprintReadWrite)
    float PersonalTargetTimer = 0.f;

    UPROPERTY(BlueprintReadWrite)
    FVector SmoothHeading = FVector::ForwardVector;

    UPROPERTY(BlueprintReadWrite)
    bool bIsDodging = false;

    UPROPERTY(BlueprintReadWrite)
    FVector DodgeHeading = FVector::ZeroVector;

    UPROPERTY(BlueprintReadWrite)
    float DodgeTimer = 0.0f;

};

UCLASS(BlueprintType)
class BOIDS_API UBoidComponentData : public UObject {
    GENERATED_BODY()
public:
    UPROPERTY(BlueprintReadOnly)
    AActor* OwnerActor = nullptr;

    UPROPERTY(BlueprintReadWrite)
    FBoidData RuntimeData;

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    UBoidSpeciesData* SpeciesData = nullptr;

    UPROPERTY(BlueprintReadOnly, Category = "Boid Runtime")
    float IndividualSpeedScale = 1.0f;
};