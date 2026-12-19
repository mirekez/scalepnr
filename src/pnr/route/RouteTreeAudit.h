#pragma once

namespace rtl { struct Net; }

namespace pnr::route_detail
{
bool malformedRouteTree(rtl::Net &net, bool report);
}
