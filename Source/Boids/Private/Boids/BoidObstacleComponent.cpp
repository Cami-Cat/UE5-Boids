#include "Boids/BoidObstacleComponent.h"
#include "Boids/BoidManager.h"

UBoidObstacleComponent::UBoidObstacleComponent() {
    PrimaryComponentTick.bCanEverTick = false; 
}

void UBoidObstacleComponent::BeginPlay() {
    Super::BeginPlay();
    ABoidManager* Manager = ABoidManager::GetBoidManagerInstance(this);
    if (Manager) {
        AActor* Owner = GetOwner();
        if (Owner) {
            Manager->RegisterStaticObstacle(Owner->GetActorLocation(), ObstacleRadius, AvoidanceForceWeight);
        }
    }
}
