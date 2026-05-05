#include <assist/cgal/task/DecimateMesh.h>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int DecimateMeshClass = core::ObjectFactory::RegisterObject()
.add<DecimateMesh>("DecimateMesh");

}
