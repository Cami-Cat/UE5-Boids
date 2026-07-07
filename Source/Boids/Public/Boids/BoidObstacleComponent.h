#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "BoidObstacleComponent.generated.h"

UCLASS(ClassGroup=(Boids), meta=(BlueprintSpawnableComponent))
class BOIDS_API UBoidObstacleComponent : public UActorComponent {
    GENERATED_BODY()

public:	
    UBoidObstacleComponent();

protected:
    virtual void BeginPlay() override;

public:
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boids | Avoidance")
    float ObstacleRadius = 600.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boids | Avoidance")
    float AvoidanceForceWeight = 250.0f;
};

USTRUCT(BlueprintType)
struct FBoidObstacle {
    GENERATED_BODY()
public:
    UPROPERTY(BlueprintReadWrite)
    FVector Location = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite)
    float Radius = 300.0f;
    UPROPERTY(BlueprintReadWrite)
    float AvoidanceForceWeight = 5.0f;
};