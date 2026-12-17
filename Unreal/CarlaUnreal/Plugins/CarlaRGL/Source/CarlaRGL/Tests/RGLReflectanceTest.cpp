#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS && defined(WITH_RGL)
#include "../RGLReflectance.h"

namespace RGLReflectanceTests
{
static RGLReflectance::FTexels MakeTexels(int32 W, int32 H, TArray<uint8> Data)
{
    RGLReflectance::FTexels T;
    T.Width = W;
    T.Height = H;
    T.Data = MoveTemp(Data);
    T.bConstant = true;
    for (uint8 V : T.Data) T.bConstant &= (V == T.Data[0]);
    return T;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FReflectanceCombinedTest, "CarlaRGL.Reflectance.CombinedTexture",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FReflectanceCombinedTest::RunTest(const FString& Parameters)
{
    // Section 0: constant 5 (4x4), section 1: unmapped, section 2: 2x2 atlas 1 2 / 3 4.
    const RGLReflectance::FTexels Constant = MakeTexels(4, 4, TArray<uint8>{5,5,5,5, 5,5,5,5, 5,5,5,5, 5,5,5,5});
    const RGLReflectance::FTexels Atlas = MakeTexels(2, 2, TArray<uint8>{1, 2, 3, 4});
    TArray<uint8> Texels;
    int32 W = 0, H = 0;
    RGLReflectance::BuildCombined({ &Constant, nullptr, &Atlas }, Texels, W, H);
    TestEqual(TEXT("width = sections x widest non-constant section"), W, 6);
    TestEqual(TEXT("height = tallest non-constant section"), H, 2);
    const TArray<uint8> Expected{ 5,5, 0,0, 1,2,
                                  5,5, 0,0, 3,4 };
    TestEqual(TEXT("texels"), Texels, Expected);

    // Only constant sections: one texel per section.
    RGLReflectance::BuildCombined({ &Constant, nullptr }, Texels, W, H);
    TestEqual(TEXT("constant-only width"), W, 2);
    TestEqual(TEXT("constant-only height"), H, 1);
    TestEqual(TEXT("constant-only texels"), Texels, TArray<uint8>{ 5, 0 });
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FReflectanceRemapTest, "CarlaRGL.Reflectance.RemapUV",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FReflectanceRemapTest::RunTest(const FString& Parameters)
{
    bool bClamped = false;
    rgl_vec2f R = RGLReflectance::RemapUV(FVector2f(0.3f, 0.7f), 1, 4, /*bConstant=*/true, bClamped);
    TestTrue(TEXT("constant section samples its strip centre"), FMath::IsNearlyEqual(R.value[0], 1.5f / 4.0f) && FMath::IsNearlyEqual(R.value[1], 0.5f));

    R = RGLReflectance::RemapUV(FVector2f(0.5f, 0.25f), 2, 4, false, bClamped);
    TestTrue(TEXT("atlas section maps into its strip"), FMath::IsNearlyEqual(R.value[0], 2.5f / 4.0f) && FMath::IsNearlyEqual(R.value[1], 0.25f));
    TestFalse(TEXT("inside [0,1) is not clamped"), bClamped);

    R = RGLReflectance::RemapUV(FVector2f(1.5f, -0.2f), 0, 2, false, bClamped);
    TestTrue(TEXT("outside [0,1) is clamped into the strip"), R.value[0] < 0.5f && R.value[0] > 0.49f && R.value[1] == 0.0f);
    TestTrue(TEXT("clamping is reported"), bClamped);
    return true;
}
} // namespace RGLReflectanceTests
#endif
