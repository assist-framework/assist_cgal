#include <assist/cgal/task/Refine2DMesh.h>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int Refine2DMeshClass = core::ObjectFactory::RegisterObject()
.add<Refine2DMesh>("Refine2DMesh");

}
