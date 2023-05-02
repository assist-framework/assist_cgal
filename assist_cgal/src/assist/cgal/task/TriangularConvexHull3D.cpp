#include <assist/cgal/task/TriangularConvexHull3D.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

    int TriangularConvexHull3DClass = core::RegisterObject("TriangularConvexHull3D")
            .add_task<TriangularConvexHull3D>();

}