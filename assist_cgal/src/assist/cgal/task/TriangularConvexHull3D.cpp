#include <assist/cgal/task/TriangularConvexHull3D.h>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int TriangularConvexHull3DClass = core::ObjectFactory::RegisterObject()
.add<TriangularConvexHull3D>("TriangularConvexHull3D");

}
